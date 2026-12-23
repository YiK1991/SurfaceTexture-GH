using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Partitions a tile domain into isotropic, directional and structured-2D patch specifications.</summary>
internal static class RegionDomainRouter
{
    internal readonly record struct PatchSpec(DemandRegionFamily Family, double UMin, double UMax, double VMin, double VMax);

    internal static List<PatchSpec> AnalyzeDomainRoute(
        TextureField field,
        double uMin,
        double uMax,
        double vMin,
        double vMax)
    {
        int w = field.Width;
        int h = field.Height;

        // Bound sampling window to at most one period along periodic multi-tile requests.
        double sampleUMax = (uMax - uMin) > 1.0 ? uMin + 1.0 : uMax;
        double sampleVMax = (vMax - vMin) > 1.0 ? vMin + 1.0 : vMax;

        long ix0 = (long)Math.Floor(uMin * w);
        long ix1 = Math.Max(ix0, (long)Math.Ceiling(sampleUMax * w) - 1L);
        long iy0 = (long)Math.Floor(vMin * h);
        long iy1 = Math.Max(iy0, (long)Math.Ceiling(sampleVMax * h) - 1L);

        long rawSpanX = Math.Max(1L, ix1 - ix0 + 1L);
        long rawSpanY = Math.Max(1L, iy1 - iy0 + 1L);
        double targetStepUv = Math.Max(
            ((rawSpanX + 127L) / 128L) / (double)w,
            ((rawSpanY + 127L) / 128L) / (double)h);
        int stepX = (int)Math.Max(1L, (long)Math.Ceiling((targetStepUv * w) - 1e-12));
        int stepY = (int)Math.Max(1L, (long)Math.Ceiling((targetStepUv * h) - 1e-12));

        int gw = (int)Math.Clamp((rawSpanX + stepX - 1L) / stepX, 1L, 128L);
        int gh = (int)Math.Clamp((rawSpanY + stepY - 1L) / stepY, 1L, 128L);
        if (gw < 3 || gh < 3)
        {
            return new List<PatchSpec> { new(DemandRegionFamily.Isotropic, uMin, uMax, vMin, vMax) };
        }

        RegionSignalTensorEvaluator.BlockSignalSummary whole = RegionSignalTensorEvaluator.ComputeGridSignalsAndSummarize(
            field, ix0, iy0, stepX, stepY, gw, gh,
            out double[] grid, out double[] gxArr, out double[] gyArr,
            out double[] jxx, out double[] jxy, out double[] jyy,
            out double[] localCoh, out double[] localTr, out double inv2DThresh);
        DemandRegionFamily wholeFamily = ClassifyFromSummary(whole);
        if (wholeFamily == DemandRegionFamily.Directional &&
            RegionSignalTensorEvaluator.HasAliasedNyquistCrossAxis(field, ix0, iy0, stepX, stepY, gw, gh, jxx, jyy))
        {
            wholeFamily = DemandRegionFamily.Isotropic;
        }

        // On multi-period tiles let single winning engine handle canonical period tiling without artificial seam cuts.
        bool spansMultiplePeriods = (uMax - uMin) > 1.0 + 1e-9 || (vMax - vMin) > 1.0 + 1e-9;
        if (!spansMultiplePeriods && gw >= 24 && gh >= 24)
        {
            int gxMid = gw / 2;
            int gyMid = gh / 2;
            RegionSignalTensorEvaluator.BlockSignalSummary q00 = RegionSignalTensorEvaluator.SummarizeGridRegion(grid, gxArr, gyArr, jxx, jxy, jyy, localCoh, localTr, gw, gh, 0, gxMid - 1, 0, gyMid - 1, inv2DThresh);
            RegionSignalTensorEvaluator.BlockSignalSummary q10 = RegionSignalTensorEvaluator.SummarizeGridRegion(grid, gxArr, gyArr, jxx, jxy, jyy, localCoh, localTr, gw, gh, gxMid, gw - 1, 0, gyMid - 1, inv2DThresh);
            RegionSignalTensorEvaluator.BlockSignalSummary q01 = RegionSignalTensorEvaluator.SummarizeGridRegion(grid, gxArr, gyArr, jxx, jxy, jyy, localCoh, localTr, gw, gh, 0, gxMid - 1, gyMid, gh - 1, inv2DThresh);
            RegionSignalTensorEvaluator.BlockSignalSummary q11 = RegionSignalTensorEvaluator.SummarizeGridRegion(grid, gxArr, gyArr, jxx, jxy, jyy, localCoh, localTr, gw, gh, gxMid, gw - 1, gyMid, gh - 1, inv2DThresh);

            DemandRegionFamily? e00 = TryClassifyStrongQuadrant(q00, whole.Amplitude);
            DemandRegionFamily? e10 = TryClassifyStrongQuadrant(q10, whole.Amplitude);
            DemandRegionFamily? e01 = TryClassifyStrongQuadrant(q01, whole.Amplitude);
            DemandRegionFamily? e11 = TryClassifyStrongQuadrant(q11, whole.Amplitude);

            if (HasContrastingStrongQuadrants(e00, e10, e01, e11))
            {
                DemandRegionFamily f00 = e00 ?? wholeFamily;
                DemandRegionFamily f10 = e10 ?? wholeFamily;
                DemandRegionFamily f01 = e01 ?? wholeFamily;
                DemandRegionFamily f11 = e11 ?? wholeFamily;

                double uMid = ResolveCleanSplitCoord(uMin, uMax, gxMid, gw, w, stepX, ix0);
                double vMid = ResolveCleanSplitCoord(vMin, vMax, gyMid, gh, h, stepY, iy0);
                return BuildQuadrantPatchList(f00, f10, f01, f11, uMin, uMid, uMax, vMin, vMid, vMax);
            }
        }

        // Multi-scale / multi-ROI fine check when coarse subsampling (step > 1) blurred or aliased fine local structure.
        if ((stepX > 1 || stepY > 1) && rawSpanX >= 16L && rawSpanY >= 16L)
        {
            long halfSpanX = rawSpanX / 2L;
            long halfSpanY = rawSpanY / 2L;

            static long ClampRoiStart(long center, int roiLen, long spanStart, long spanLen) =>
                Math.Clamp(center - (roiLen / 2L), spanStart, spanStart + spanLen - roiLen);

            int roiW = (int)Math.Min(rawSpanX, 96L);
            int roiH = (int)Math.Min(rawSpanY, 96L);
            long ctrX = ClampRoiStart(ix0 + halfSpanX, roiW, ix0, rawSpanX);
            long ctrY = ClampRoiStart(iy0 + halfSpanY, roiH, iy0, rawSpanY);

            int qRoiW = (int)Math.Min(halfSpanX, 80L);
            int qRoiH = (int)Math.Min(halfSpanY, 80L);
            if (rawSpanX >= 64L && rawSpanY >= 64L && qRoiW >= 16 && qRoiH >= 16)
            {
                long q00X = ClampRoiStart(ix0 + (halfSpanX / 2L), qRoiW, ix0, halfSpanX);
                long q00Y = ClampRoiStart(iy0 + (halfSpanY / 2L), qRoiH, iy0, halfSpanY);
                long q10X = ClampRoiStart(ix0 + halfSpanX + ((rawSpanX - halfSpanX) / 2L), qRoiW, ix0 + halfSpanX, rawSpanX - halfSpanX);
                long q01Y = ClampRoiStart(iy0 + halfSpanY + ((rawSpanY - halfSpanY) / 2L), qRoiH, iy0 + halfSpanY, rawSpanY - halfSpanY);

                RegionSignalTensorEvaluator.BlockSignalSummary f00 = RegionSignalTensorEvaluator.ComputeFineWindowSummary(field, q00X, q00Y, qRoiW, qRoiH, out RegionSignalTensorEvaluator.TensorAccum a00);
                RegionSignalTensorEvaluator.BlockSignalSummary f10 = RegionSignalTensorEvaluator.ComputeFineWindowSummary(field, q10X, q00Y, qRoiW, qRoiH, out RegionSignalTensorEvaluator.TensorAccum a10);
                RegionSignalTensorEvaluator.BlockSignalSummary f01 = RegionSignalTensorEvaluator.ComputeFineWindowSummary(field, q00X, q01Y, qRoiW, qRoiH, out RegionSignalTensorEvaluator.TensorAccum a01);
                RegionSignalTensorEvaluator.BlockSignalSummary f11 = RegionSignalTensorEvaluator.ComputeFineWindowSummary(field, q10X, q01Y, qRoiW, qRoiH, out RegionSignalTensorEvaluator.TensorAccum a11);
                RegionSignalTensorEvaluator.BlockSignalSummary fCtr = RegionSignalTensorEvaluator.ComputeFineWindowSummary(field, ctrX, ctrY, roiW, roiH, out RegionSignalTensorEvaluator.TensorAccum aCtr);

                RegionSignalTensorEvaluator.BlockSignalSummary pooledFine = RegionSignalTensorEvaluator.PoolAccumulators(a00, a10, a01, a11, aCtr);
                DemandRegionFamily pooledFamily = ClassifyFromSummary(pooledFine);

                if (wholeFamily == DemandRegionFamily.Isotropic)
                {
                    if (!spansMultiplePeriods && gw >= 24 && gh >= 24)
                    {
                        double refAmp = Math.Max(whole.Amplitude, pooledFine.Amplitude);
                        DemandRegionFamily? fe00 = TryClassifyStrongQuadrant(f00, refAmp);
                        DemandRegionFamily? fe10 = TryClassifyStrongQuadrant(f10, refAmp);
                        DemandRegionFamily? fe01 = TryClassifyStrongQuadrant(f01, refAmp);
                        DemandRegionFamily? fe11 = TryClassifyStrongQuadrant(f11, refAmp);
                        if (HasContrastingStrongQuadrants(fe00, fe10, fe01, fe11))
                        {
                            double uMid = ResolveCleanSplitCoord(uMin, uMax, gw / 2, gw, w, stepX, ix0);
                            double vMid = ResolveCleanSplitCoord(vMin, vMax, gh / 2, gh, h, stepY, iy0);
                            return BuildQuadrantPatchList(
                                fe00 ?? DemandRegionFamily.Isotropic,
                                fe10 ?? DemandRegionFamily.Isotropic,
                                fe01 ?? DemandRegionFamily.Isotropic,
                                fe11 ?? DemandRegionFamily.Isotropic,
                                uMin, uMid, uMax, vMin, vMid, vMax);
                        }
                    }

                    if (pooledFamily != DemandRegionFamily.Isotropic)
                    {
                        wholeFamily = pooledFamily;
                    }
                    else
                    {
                        DemandRegionFamily[] rois = { ClassifyFromSummary(fCtr), ClassifyFromSummary(f00), ClassifyFromSummary(f10), ClassifyFromSummary(f01), ClassifyFromSummary(f11) };
                        for (int r = 0; r < rois.Length; r++)
                        {
                            if (rois[r] != DemandRegionFamily.Isotropic)
                            {
                                wholeFamily = rois[r];
                                break;
                            }
                        }
                    }
                }
                else if (wholeFamily == DemandRegionFamily.Structured2D &&
                         pooledFine.Amplitude >= 0.25 * Math.Max(1e-9, whole.Amplitude) &&
                         pooledFine.BlockCoherence >= 0.55 &&
                         pooledFine.OrthoCrossingScore < 0.25 &&
                         (pooledFamily == DemandRegionFamily.Directional ||
                          (pooledFine.BlockCoherence >= 0.72 && pooledFine.OrthoCrossingScore < 0.12)))
                {
                    wholeFamily = DemandRegionFamily.Directional;
                }

                return new List<PatchSpec> { new(wholeFamily, uMin, uMax, vMin, vMax) };
            }

            RegionSignalTensorEvaluator.BlockSignalSummary fine = RegionSignalTensorEvaluator.ComputeFineWindowSummary(field, ctrX, ctrY, roiW, roiH, out _);
            DemandRegionFamily fineFamily = ClassifyFromSummary(fine);
            if (wholeFamily == DemandRegionFamily.Isotropic)
            {
                wholeFamily = fineFamily;
            }
            else if (wholeFamily == DemandRegionFamily.Structured2D &&
                     fineFamily == DemandRegionFamily.Directional &&
                     fine.BlockCoherence >= 0.55 &&
                     fine.OrthoCrossingScore < 0.25)
            {
                wholeFamily = DemandRegionFamily.Directional;
            }
        }

        return new List<PatchSpec> { new(wholeFamily, uMin, uMax, vMin, vMax) };
    }

    private static List<PatchSpec> BuildQuadrantPatchList(
        DemandRegionFamily f00, DemandRegionFamily f10, DemandRegionFamily f01, DemandRegionFamily f11,
        double uMin, double uMid, double uMax, double vMin, double vMid, double vMax)
    {
        if (f00 == f01 && f10 == f11 && f00 != f10)
        {
            return new List<PatchSpec>
            {
                new(f00, uMin, uMid, vMin, vMax),
                new(f10, uMid, uMax, vMin, vMax),
            };
        }

        if (f00 == f10 && f01 == f11 && f00 != f01)
        {
            return new List<PatchSpec>
            {
                new(f00, uMin, uMax, vMin, vMid),
                new(f01, uMin, uMax, vMid, vMax),
            };
        }

        return new List<PatchSpec>
        {
            new(f00, uMin, uMid, vMin, vMid),
            new(f10, uMid, uMax, vMin, vMid),
            new(f01, uMin, uMid, vMid, vMax),
            new(f11, uMid, uMax, vMid, vMax),
        };
    }

    private static double ResolveCleanSplitCoord(
        double minCoord,
        double maxCoord,
        int gridMid,
        int gridDim,
        int texDim,
        int step,
        long ixStart)
    {
        double rawMid = minCoord + ((maxCoord - minCoord) * (gridMid / (double)gridDim));
        double snapped = (ixStart + ((long)gridMid * step) + 0.5) / texDim;
        double margin = 0.1 * (maxCoord - minCoord);
        if (snapped > minCoord + margin && snapped < maxCoord - margin)
        {
            return snapped;
        }

        return rawMid;
    }

    private static DemandRegionFamily ClassifyFromSummary(in RegionSignalTensorEvaluator.BlockSignalSummary s)
    {
        bool strongCrossing2D = s.MeanCoherence >= 0.52 &&
                                s.EnergyWeightedCoherence >= 0.47 &&
                                s.OrthoCrossingScore >= 0.55;
        if (s.Amplitude <= 1e-9 ||
            (!strongCrossing2D && s.EnergyWeightedCoherence < 0.50 && s.BlockCoherence < 0.45 && s.FlatCellFraction < 0.35))
        {
            return DemandRegionFamily.Isotropic;
        }

        bool globalDirectional = s.BlockCoherence >= 0.55 && !(s.FlatCellFraction >= 0.50 && s.OrthoCrossingScore >= 0.05);
        bool curvedDirectional = s.MeanCoherence >= 0.90 &&
                                 s.EnergyWeightedCoherence >= 0.94 &&
                                 s.OrthoCrossingScore < 0.85 &&
                                 !(s.FlatCellFraction >= 0.50 && s.OrthoCrossingScore >= 0.05);
        if (globalDirectional || curvedDirectional)
        {
            return DemandRegionFamily.Directional;
        }

        return DemandRegionFamily.Structured2D;
    }

    private static DemandRegionFamily? TryClassifyStrongQuadrant(in RegionSignalTensorEvaluator.BlockSignalSummary q, double wholeAmplitude)
    {
        if (q.Amplitude <= 0.05 * Math.Max(1e-9, wholeAmplitude))
        {
            return null;
        }

        if (q.BlockCoherence < 0.35 && q.EnergyWeightedCoherence < 0.40 && q.FlatCellFraction < 0.25)
        {
            return DemandRegionFamily.Isotropic;
        }

        if ((q.BlockCoherence >= 0.82 || (q.MeanCoherence >= 0.92 && q.EnergyWeightedCoherence >= 0.95)) &&
            q.OrthoCrossingScore < 0.03 &&
            q.FlatCellFraction < 0.35)
        {
            return DemandRegionFamily.Directional;
        }

        if (q.BlockCoherence < 0.45 &&
            q.EnergyWeightedCoherence >= 0.55 &&
            (q.OrthoCrossingScore >= 0.35 || q.FlatCellFraction >= 0.45))
        {
            return DemandRegionFamily.Structured2D;
        }

        return null;
    }

    private static bool HasContrastingStrongQuadrants(
        DemandRegionFamily? e00,
        DemandRegionFamily? e10,
        DemandRegionFamily? e01,
        DemandRegionFamily? e11)
    {
        Span<DemandRegionFamily?> items = stackalloc DemandRegionFamily?[] { e00, e10, e01, e11 };
        DemandRegionFamily? first = null;
        for (int i = 0; i < items.Length; i++)
        {
            if (items[i] is not { } current) continue;
            if (first is null) first = current;
            else if (current != first.Value) return true;
        }

        return false;
    }
}
