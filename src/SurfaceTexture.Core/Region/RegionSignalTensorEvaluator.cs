using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Computes multi-scale directional structure tensors and anisotropy summaries for region routing.</summary>
internal static class RegionSignalTensorEvaluator
{
    internal readonly record struct BlockSignalSummary(
        double Amplitude, double MeanCoherence, double EnergyWeightedCoherence,
        double BlockCoherence, double FlatCellFraction, double OrthoCrossingScore);

    internal readonly record struct TensorAccum(
        double MinV, double MaxV, double TotJxx, double TotJxy, double TotJyy,
        double SumCoh, double SumWCoh, double SumTr, int CellCount, int FlatCells, int TotalCells,
        double Bin0, double Bin1, double Bin2, double Bin3);

    internal static BlockSignalSummary ComputeGridSignalsAndSummarize(
        TextureField field, long ix0, long iy0, int stepX, int stepY, int gw, int gh,
        out double[] grid, out double[] gxArr, out double[] gyArr,
        out double[] jxx, out double[] jxy, out double[] jyy,
        out double[] localCoh, out double[] localTr, out double inv2DThresh)
    {
        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;
        int gridLen = gw * gh;
        grid = new double[gridLen];
        gxArr = new double[gridLen];
        gyArr = new double[gridLen];
        jxx = new double[gridLen];
        jxy = new double[gridLen];
        jyy = new double[gridLen];

        // Classify intrinsic texture structure in normalized material domain (u, v),
        // independent of physical PeriodU/PeriodV scaling.
        double du = stepX / (double)w;
        double dv = stepY / (double)h;
        double inv2Du = 0.5 / du;
        double inv2Dv = 0.5 / dv;
        inv2DThresh = Math.Sqrt(0.5 * ((inv2Du * inv2Du) + (inv2Dv * inv2Dv)));

        for (int gy = 0; gy < gh; gy++)
        {
            long iy = iy0 + ((long)gy * stepY);
            int ym = WrapIndex(iy - stepY, h) * w;
            int y0 = WrapIndex(iy, h) * w;
            int yp = WrapIndex(iy + stepY, h) * w;
            int dstRow = gy * gw;
            for (int gx = 0; gx < gw; gx++)
            {
                long ix = ix0 + ((long)gx * stepX);
                int xm = WrapIndex(ix - stepX, w);
                int x0 = WrapIndex(ix, w);
                int xp = WrapIndex(ix + stepX, w);
                double c = samples[y0 + x0];
                double gradU = (samples[y0 + xp] - samples[y0 + xm]) * inv2Du;
                double gradV = (samples[yp + x0] - samples[ym + x0]) * inv2Dv;
                int idx = dstRow + gx;
                grid[idx] = c;
                gxArr[idx] = gradU;
                gyArr[idx] = gradV;
                jxx[idx] = gradU * gradU;
                jxy[idx] = gradU * gradV;
                jyy[idx] = gradV * gradV;
            }
        }

        var tmpXx = new double[gridLen];
        var tmpXy = new double[gridLen];
        var tmpYy = new double[gridLen];
        for (int gy = 0; gy < gh; gy++)
        {
            int row = gy * gw;
            for (int gx = 0; gx < gw; gx++)
            {
                double sxx = 0.0;
                double sxy = 0.0;
                double syy = 0.0;
                for (int k = -2; k <= 2; k++)
                {
                    double wt = k switch { -2 or 2 => 1.0 / 16.0, -1 or 1 => 4.0 / 16.0, _ => 6.0 / 16.0 };
                    int sx = Math.Clamp(gx + k, 0, gw - 1);
                    int src = row + sx;
                    sxx += wt * jxx[src];
                    sxy += wt * jxy[src];
                    syy += wt * jyy[src];
                }

                tmpXx[row + gx] = sxx;
                tmpXy[row + gx] = sxy;
                tmpYy[row + gx] = syy;
            }
        }

        localCoh = new double[gridLen];
        localTr = new double[gridLen];
        for (int gy = 0; gy < gh; gy++)
        {
            int dstRow = gy * gw;
            for (int gx = 0; gx < gw; gx++)
            {
                double sxx = 0.0;
                double sxy = 0.0;
                double syy = 0.0;
                for (int k = -2; k <= 2; k++)
                {
                    double wt = k switch { -2 or 2 => 1.0 / 16.0, -1 or 1 => 4.0 / 16.0, _ => 6.0 / 16.0 };
                    int sy = Math.Clamp(gy + k, 0, gh - 1);
                    int src = (sy * gw) + gx;
                    sxx += wt * tmpXx[src];
                    sxy += wt * tmpXy[src];
                    syy += wt * tmpYy[src];
                }

                double tr = sxx + syy;
                DecomposeSymmetricTensor(sxx, sxy, syy, out double l1, out double l2);
                double coh = tr > 1e-18 ? Math.Pow((l1 - l2) / tr, 2.0) : 0.0;
                localCoh[dstRow + gx] = coh;
                localTr[dstRow + gx] = tr;
            }
        }

        return SummarizeGridRegion(
            grid, gxArr, gyArr, jxx, jxy, jyy, localCoh, localTr, gw, gh,
            0, gw - 1, 0, gh - 1, inv2DThresh, out _);
    }

    internal static bool HasAliasedNyquistCrossAxis(
        TextureField field,
        long ix0,
        long iy0,
        int stepX,
        int stepY,
        int gw,
        int gh,
        double[] jxx,
        double[] jyy)
    {
        double sumX = 0.0;
        double sumY = 0.0;
        for (int i = 0; i < jxx.Length; i++)
        {
            sumX += jxx[i];
            sumY += jyy[i];
        }

        double maxAxis = Math.Max(sumX, sumY);
        if (maxAxis <= 1e-18)
        {
            return false;
        }

        bool weakV = sumY < 0.05 * sumX;
        bool weakU = sumX < 0.05 * sumY;
        if (!weakV && !weakU)
        {
            return false;
        }

        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;
        double invStep = weakV ? h / (double)stepY : w / (double)stepX;
        double oneStepEnergy = 0.0;
        for (int gy = 0; gy < gh; gy++)
        {
            long iy = iy0 + ((long)gy * stepY);
            int y0 = WrapIndex(iy, h) * w;
            int yp = WrapIndex(iy + stepY, h) * w;
            for (int gx = 0; gx < gw; gx++)
            {
                long ix = ix0 + ((long)gx * stepX);
                int x0 = WrapIndex(ix, w);
                int xp = WrapIndex(ix + stepX, w);
                double diff = weakV
                    ? (samples[yp + x0] - samples[y0 + x0]) * invStep
                    : (samples[y0 + xp] - samples[y0 + x0]) * invStep;
                oneStepEnergy += diff * diff;
            }
        }

        return oneStepEnergy > 0.25 * maxAxis;
    }

    internal static BlockSignalSummary ComputeFineWindowSummary(
        TextureField field,
        long ix0,
        long iy0,
        int gw,
        int gh,
        out TensorAccum accum)
    {
        ComputeGridSignalsAndSummarize(
            field, ix0, iy0, stepX: 1, stepY: 1, gw, gh,
            out double[] grid, out double[] gxArr, out double[] gyArr,
            out double[] jxx, out double[] jxy, out double[] jyy,
            out double[] localCoh, out double[] localTr, out double inv2DThresh);
        return SummarizeGridRegion(
            grid, gxArr, gyArr, jxx, jxy, jyy, localCoh, localTr, gw, gh,
            0, gw - 1, 0, gh - 1, inv2DThresh, out accum);
    }

    internal static BlockSignalSummary PoolAccumulators(
        in TensorAccum a0,
        in TensorAccum a1,
        in TensorAccum a2,
        in TensorAccum a3,
        in TensorAccum a4)
    {
        double minV = Math.Min(a0.MinV, Math.Min(Math.Min(a1.MinV, a2.MinV), Math.Min(a3.MinV, a4.MinV)));
        double maxV = Math.Max(a0.MaxV, Math.Max(Math.Max(a1.MaxV, a2.MaxV), Math.Max(a3.MaxV, a4.MaxV)));
        double amp = Math.Max(0.0, maxV - minV);
        double totJxx = a0.TotJxx + a1.TotJxx + a2.TotJxx + a3.TotJxx + a4.TotJxx;
        double totJxy = a0.TotJxy + a1.TotJxy + a2.TotJxy + a3.TotJxy + a4.TotJxy;
        double totJyy = a0.TotJyy + a1.TotJyy + a2.TotJyy + a3.TotJyy + a4.TotJyy;
        double sumCoh = a0.SumCoh + a1.SumCoh + a2.SumCoh + a3.SumCoh + a4.SumCoh;
        double sumWCoh = a0.SumWCoh + a1.SumWCoh + a2.SumWCoh + a3.SumWCoh + a4.SumWCoh;
        double sumTr = a0.SumTr + a1.SumTr + a2.SumTr + a3.SumTr + a4.SumTr;
        int cellCount = a0.CellCount + a1.CellCount + a2.CellCount + a3.CellCount + a4.CellCount;
        int flatCells = a0.FlatCells + a1.FlatCells + a2.FlatCells + a3.FlatCells + a4.FlatCells;
        int totalCells = Math.Max(1, a0.TotalCells + a1.TotalCells + a2.TotalCells + a3.TotalCells + a4.TotalCells);
        double b0 = a0.Bin0 + a1.Bin0 + a2.Bin0 + a3.Bin0 + a4.Bin0;
        double b1 = a0.Bin1 + a1.Bin1 + a2.Bin1 + a3.Bin1 + a4.Bin1;
        double b2 = a0.Bin2 + a1.Bin2 + a2.Bin2 + a3.Bin2 + a4.Bin2;
        double b3 = a0.Bin3 + a1.Bin3 + a2.Bin3 + a3.Bin3 + a4.Bin3;
        return FinalizeSummary(amp, totJxx, totJxy, totJyy, sumCoh, sumWCoh, sumTr, cellCount, flatCells, totalCells, b0, b1, b2, b3);
    }

    internal static BlockSignalSummary SummarizeGridRegion(
        double[] grid,
        double[] gxArr,
        double[] gyArr,
        double[] jxx,
        double[] jxy,
        double[] jyy,
        double[] localCoh,
        double[] localTr,
        int gw,
        int gh,
        int x0,
        int x1,
        int y0,
        int y1,
        double inv2DThresh) =>
        SummarizeGridRegion(grid, gxArr, gyArr, jxx, jxy, jyy, localCoh, localTr, gw, gh, x0, x1, y0, y1, inv2DThresh, out _);

    internal static BlockSignalSummary SummarizeGridRegion(
        double[] grid, double[] gxArr, double[] gyArr, double[] jxx, double[] jxy, double[] jyy,
        double[] localCoh, double[] localTr, int gw, int gh, int x0, int x1, int y0, int y1,
        double inv2DThresh, out TensorAccum accum)
    {
        double minV = 1.0;
        double maxV = 0.0;
        for (int gy = y0; gy <= y1; gy++)
        {
            int row = gy * gw;
            for (int gx = x0; gx <= x1; gx++)
            {
                double v = grid[row + gx];
                if (v < minV) minV = v;
                if (v > maxV) maxV = v;
            }
        }

        double amp = Math.Max(0.0, maxV - minV);
        double flatTol = 0.02 * Math.Max(1e-9, amp);
        int flatCells = 0;
        int totalCells = Math.Max(1, (x1 - x0) * (y1 - y0));

        double totJxx = 0.0;
        double totJxy = 0.0;
        double totJyy = 0.0;
        double sumCoh = 0.0;
        double sumWCoh = 0.0;
        double sumTr = 0.0;
        Span<double> bins = stackalloc double[4];
        double gradThresh = 0.02 * Math.Max(1e-9, amp) * inv2DThresh;
        int cellCount = (x1 - x0 + 1) * (y1 - y0 + 1);

        for (int gy = y0; gy <= y1; gy++)
        {
            int row = gy * gw;
            for (int gx = x0; gx <= x1; gx++)
            {
                int idx = row + gx;
                totJxx += jxx[idx];
                totJxy += jxy[idx];
                totJyy += jyy[idx];
                double coh = localCoh[idx];
                double tr = localTr[idx];
                sumCoh += coh;
                sumWCoh += tr * coh;
                sumTr += tr;

                double gvx = gxArr[idx];
                double gvy = gyArr[idx];
                double mag = Math.Sqrt((gvx * gvx) + (gvy * gvy));
                if (mag > gradThresh)
                {
                    double ang = Math.Atan2(gvy, gvx);
                    if (ang < 0.0) ang += Math.PI;
                    int bin = ((int)Math.Round(ang / (Math.PI * 0.25))) & 3;
                    bins[bin] += mag;
                }

                if (gx < x1 && gy < y1 && gx + 1 < gw && gy + 1 < gh)
                {
                    double s00 = grid[idx];
                    double s10 = grid[idx + 1];
                    double s01 = grid[idx + gw];
                    double s11 = grid[idx + gw + 1];
                    double lo = Math.Min(Math.Min(s00, s10), Math.Min(s01, s11));
                    double hi = Math.Max(Math.Max(s00, s10), Math.Max(s01, s11));
                    if ((hi - lo) <= flatTol)
                    {
                        flatCells++;
                    }
                }
            }
        }

        accum = new TensorAccum(minV, maxV, totJxx, totJxy, totJyy, sumCoh, sumWCoh, sumTr, cellCount, flatCells, totalCells, bins[0], bins[1], bins[2], bins[3]);
        return FinalizeSummary(amp, totJxx, totJxy, totJyy, sumCoh, sumWCoh, sumTr, cellCount, flatCells, totalCells, bins[0], bins[1], bins[2], bins[3]);
    }

    private static BlockSignalSummary FinalizeSummary(
        double amp, double totJxx, double totJxy, double totJyy, double sumCoh, double sumWCoh, double sumTr,
        int cellCount, int flatCells, int totalCells, double bin0, double bin1, double bin2, double bin3)
    {
        double blockTr = totJxx + totJyy;
        DecomposeSymmetricTensor(totJxx, totJxy, totJyy, out double bl1, out double bl2);
        double blockCoh = blockTr > 1e-18 ? Math.Pow((bl1 - bl2) / blockTr, 2.0) : 0.0;
        double meanCoh = cellCount > 0 ? sumCoh / cellCount : 0.0;
        double wCoh = sumTr > 1e-18 ? sumWCoh / sumTr : 0.0;
        double flatFrac = flatCells / (double)totalCells;

        double sumBins = bin0 + bin1 + bin2 + bin3 + 1e-12;
        double hvOrtho = Math.Min(bin0, bin2) / Math.Max(1e-12, Math.Max(bin0, bin2));
        double hvShare = (bin0 + bin2) / sumBins;
        double dOrtho = Math.Min(bin1, bin3) / Math.Max(1e-12, Math.Max(bin1, bin3));
        double dShare = (bin1 + bin3) / sumBins;
        double orthoCross = Math.Max(hvOrtho * hvShare, dOrtho * dShare);

        return new BlockSignalSummary(amp, meanCoh, wCoh, blockCoh, flatFrac, orthoCross);
    }

    private static void DecomposeSymmetricTensor(double sxx, double sxy, double syy, out double l1, out double l2)
    {
        double trace = sxx + syy;
        double diff = sxx - syy;
        double disc = Math.Sqrt(Math.Max(0.0, (diff * diff) + (4.0 * sxy * sxy)));
        l1 = 0.5 * (trace + disc);
        l2 = 0.5 * (trace - disc);
    }

    private static double Cross2DUv(DemandMeshVertex a, DemandMeshVertex b, DemandMeshVertex c) =>
        ((b.U - a.U) * (c.V - a.V)) - ((b.V - a.V) * (c.U - a.U));

    private static int WrapIndex(long index, int length)
    {
        long wrapped = index % length;
        return (int)(wrapped < 0 ? wrapped + length : wrapped);
    }
}
