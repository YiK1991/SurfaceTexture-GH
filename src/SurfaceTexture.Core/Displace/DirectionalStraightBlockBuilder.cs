using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Straight directional groove block detection and cross-section seeding.</summary>
internal static class DirectionalStraightBlockBuilder
{
    internal static bool TryBuildStraightDirectionalBlock(
        DemandFieldIndex index,
        DirectionalTensorGrid.TensorGrid tensorGrid,
        double height,
        double localAllow,
        DirectionalDemandOptions options,
        int budget,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double blockNx,
        double blockNy,
        List<DirectionalTensorGrid.BlockPolygon> polygons,
        ref DirectionalTensorGrid.DirectionalBuildStats stats)
    {
        double physTx = -blockNy;
        double physTy = blockNx;
        double tu = physTx / tensorGrid.PeriodU;
        double tv = physTy / tensorGrid.PeriodV;
        bool horizontalMode = Math.Abs(tu) >= Math.Abs(tv);

        double a0 = horizontalMode ? uMin : vMin;
        double a1 = horizontalMode ? uMax : vMax;
        double b0 = horizontalMode ? vMin : uMin;
        double b1 = horizontalMode ? vMax : uMax;
        double periodA = horizontalMode ? tensorGrid.PeriodU : tensorGrid.PeriodV;
        double periodB = horizontalMode ? tensorGrid.PeriodV : tensorGrid.PeriodU;
        int texW = horizontalMode ? index.Width : index.Height;
        int texH = horizontalMode ? index.Height : index.Width;

        double da = a1 - a0;
        double db = b1 - b0;
        double nTexA = da * texW;
        double blockSlope = horizontalMode
            ? (Math.Abs(tu) > 1e-12 ? tv / tu : 0.0)
            : (Math.Abs(tv) > 1e-12 ? tu / tv : 0.0);
        blockSlope = Math.Clamp(blockSlope, -1.05, 1.05);

        double absHeight = Math.Abs(height);
        double physPerA = Math.Sqrt((periodA * periodA) + (blockSlope * periodB * blockSlope * periodB));
        double nDotB = horizontalMode ? Math.Abs(blockNy) : Math.Abs(blockNx);
        double physPerBOrth = Math.Max(0.25, nDotB) * periodB;

        double SampleAb(double a, double b) =>
            horizontalMode
                ? index.Field.SampleRepeatSmooth(a, b)
                : index.Field.SampleRepeatSmooth(b, a);

        // Reuse already computed TensorGrid derivatives (no second dense Hessian allocation).
        int sliceCount = Math.Clamp((int)Math.Ceiling(nTexA), 1, 64);
        Span<double> sliceDomTx = stackalloc double[sliceCount];
        Span<double> sliceDomTy = stackalloc double[sliceCount];
        Span<double> sliceSumEnergy = stackalloc double[sliceCount];

        DirectionalTensorGrid.BlockDerivativeProfile deriv = tensorGrid.AnalyzeBlockAlongAxis(
            uMin,
            uMax,
            vMin,
            vMax,
            horizontalMode,
            physTx,
            physTy,
            sliceDomTx,
            sliceDomTy,
            sliceSumEnergy);

        double sLowCorner = Math.Min(b0, b0 - (blockSlope * da));
        double sHighCorner = Math.Max(b1, b1 - (blockSlope * da));
        double sSpan = sHighCorner - sLowCorner;
        double minStepA = Math.Max(options.MinSubTexelSpan / Math.Max(1, texW), 1e-7 * da);
        double pinchEps = Math.Max(DirectionalTensorGrid.PinchEpsFraction * Math.Max(1e-12, db), 1e-8);

        if (!IsStraightAlongGroove(
                a0,
                da,
                b0,
                b1,
                sLowCorner,
                sSpan,
                blockSlope,
                physPerA,
                absHeight,
                localAllow,
                deriv,
                SampleAb,
                ref stats.SampleEvaluations))
        {
            return false;
        }

        stats.DirectionalBlockCount++;

        // 1. Seed cross-groove contours from actual extrema and 1D chord-error refinement.
        List<double> uniqueSeeds = BuildCrossSectionSeeds(
            a0,
            da,
            b0,
            b1,
            sLowCorner,
            sHighCorner,
            blockSlope,
            physPerBOrth,
            texH,
            absHeight,
            localAllow,
            budget,
            deriv.MaxAbsKPerp,
            SampleAb,
            ref stats.SampleEvaluations);

        double crossTarget = 0.95 * localAllow;
        double minCrossGap = Math.Max(0.45 / Math.Max(1, texH), Math.Max(options.MinSubTexelSpan / Math.Max(1, texH), 1e-7 * db));
        int domainCurveCap = Math.Max(16, (int)Math.Ceiling(sSpan * texH * 2.5));
        int maxCurveCap = Math.Min(Math.Clamp(budget + 1, 8, 512), domainCurveCap);
        double pruneTarget = 0.85 * localAllow;
        double minStripStationStep = Math.Max(0.85 / Math.Max(1, texW), minStepA);
        int blockResidualCap = Math.Min(options.MaxResidualRefinementOps ?? 65536, stats.ResidualRefinementOps + Math.Max(24, budget));

        double[] seeds = DirectionalStraightSeedRefiner.RefineAndPruneStraightSeeds(
            uniqueSeeds,
            a0,
            a1,
            da,
            b0,
            b1,
            blockSlope,
            texH,
            absHeight,
            crossTarget,
            pruneTarget,
            minCrossGap,
            maxCurveCap,
            blockResidualCap,
            SampleAb,
            ref stats);

        stats.ContourPolylineCount += seeds.Length;
        var simplifiedCurves = new List<List<(double A, double B)>>(seeds.Length);
        for (int k = 0; k < seeds.Length; k++)
        {
            if (k == 0)
            {
                simplifiedCurves.Add(new List<(double A, double B)>(2) { (a0, b0), (a1, b0) });
            }
            else if (k == seeds.Length - 1)
            {
                simplifiedCurves.Add(new List<(double A, double B)>(2) { (a0, b1), (a1, b1) });
            }
            else
            {
                simplifiedCurves.Add(DirectionalStraightSeedRefiner.BuildClippedStraightChain(seeds[k], a0, a1, da, b0, b1, blockSlope, pinchEps));
            }
        }

        DirectionalStraightSeedRefiner.EnforceSimplifiedOrderingAndWeld(simplifiedCurves, b0, b1, pinchEps);

        // 2. Post-simplification strip verification with per-vertex Z cache & geometric min-step safety guard.
        DirectionalStraightSeedRefiner.RefineSimplifiedStripsAgainstError(
            simplifiedCurves,
            b0,
            b1,
            pinchEps,
            minStripStationStep,
            absHeight,
            1.15 * localAllow,
            maxPasses: 1,
            blockResidualCap,
            SampleAb,
            ref stats.SampleEvaluations,
            ref stats.ResidualRefinementOps);

        // Ensure any kissed/pinched coordinate shared across neighboring chains matches bit-identically on both chains.
        DirectionalStripEmitter.SynchronizePinchVerticesAcrossChains(simplifiedCurves, b0, b1);

        // 3. Extract non-touching simple strip polygons between consecutive simplified straight chains.
        for (int k = 0; k + 1 < simplifiedCurves.Count; k++)
        {
            DirectionalStripEmitter.EmitStripPolygonsBetweenCurves(
                simplifiedCurves[k],
                simplifiedCurves[k + 1],
                height,
                pinchEps,
                horizontalMode,
                absHeight,
                localAllow,
                index,
                SampleAb,
                polygons,
                ref stats);
        }

        return true;
    }

    private static bool IsStraightAlongGroove(
        double a0,
        double da,
        double b0,
        double b1,
        double sLowCorner,
        double sSpan,
        double blockSlope,
        double physPerA,
        double absHeight,
        double localAllow,
        DirectionalTensorGrid.BlockDerivativeProfile deriv,
        DirectionalStraightSeedRefiner.SampleAbDelegate sampleAb,
        ref int evalCount)
    {
        double totalPhysA = da * physPerA;
        double totalSliceBendMm = 0.125 * absHeight * deriv.MaxGradNorm * totalPhysA * deriv.MaxSliceTangentSinDeviation;
        if (totalSliceBendMm > 0.45 * localAllow ||
            deriv.MaxSliceTangentSinDeviation > 0.08 ||
            sSpan <= 1e-13)
        {
            return false;
        }

        // Verify exact SampleAb invariance directly at 3 streamlines across 5 stations (catches both FD noise and curvature).
        double straightTolMm = 0.35 * localAllow;
        for (int p = 1; p <= 3; p++)
        {
            double s = sLowCorner + ((sSpan * p) * 0.25);
            double tStart;
            double tEnd;
            if (Math.Abs(blockSlope) <= 1e-12)
            {
                tStart = 0.0;
                tEnd = da;
            }
            else
            {
                double t0 = (b0 - s) / blockSlope;
                double t1 = (b1 - s) / blockSlope;
                tStart = Math.Max(0.0, Math.Min(t0, t1));
                tEnd = Math.Min(da, Math.Max(t0, t1));
            }

            if (tEnd - tStart <= 0.10 * da)
            {
                continue;
            }

            double zStart = sampleAb(a0 + tStart, Math.Clamp(s + (blockSlope * tStart), b0, b1));
            double zEnd = sampleAb(a0 + tEnd, Math.Clamp(s + (blockSlope * tEnd), b0, b1));
            evalCount += 2;

            for (int q = 1; q <= 3; q++)
            {
                double f = q * 0.25;
                double t = tStart + ((tEnd - tStart) * f);
                double zQ = sampleAb(a0 + t, Math.Clamp(s + (blockSlope * t), b0, b1));
                evalCount++;
                if (absHeight * Math.Abs(zQ - (zStart + ((zEnd - zStart) * f))) > straightTolMm)
                {
                    return false;
                }
            }
        }

        return true;
    }

    private static (double A, double B) EvaluateCrossScanPoint(
        double s,
        double a0,
        double da,
        double b0,
        double b1,
        double blockSlope)
    {
        if (Math.Abs(blockSlope) <= 1e-12)
        {
            return (a0 + (0.5 * da), Math.Clamp(s, b0, b1));
        }

        double t0 = (b0 - s) / blockSlope;
        double t1 = (b1 - s) / blockSlope;
        double tEnter = Math.Max(0.0, Math.Min(t0, t1));
        double tExit = Math.Min(da, Math.Max(t0, t1));
        double tMid = tEnter <= tExit
            ? 0.5 * (tEnter + tExit)
            : Math.Clamp(0.5 * (t0 + t1), 0.0, da);
        return (a0 + tMid, Math.Clamp(s + (blockSlope * tMid), b0, b1));
    }

    private static List<double> BuildCrossSectionSeeds(
        double a0,
        double da,
        double b0,
        double b1,
        double sLowCorner,
        double sHighCorner,
        double blockSlope,
        double physPerBOrth,
        int texH,
        double absHeight,
        double localAllow,
        int budget,
        double maxAbsKPerp,
        DirectionalStraightSeedRefiner.SampleAbDelegate sampleAb,
        ref int evalCount)
    {
        var seeds = new List<double>(32)
        {
            sLowCorner,
            b0,
            b0 - (blockSlope * da),
            b1,
            b1 - (blockSlope * da),
            sHighCorner,
        };

        double sSpan = sHighCorner - sLowCorner;
        double seedMergeEps = 1e-9 / Math.Max(1, texH);
        if (sSpan > seedMergeEps)
        {
            double blockCrossPhys = sSpan * physPerBOrth;
            double kPerpBoundMm = 0.125 * absHeight * maxAbsKPerp * blockCrossPhys * blockCrossPhys;
            bool skipFullScan = false;
            if (kPerpBoundMm <= 0.20 * localAllow)
            {
                // Confirm linearity across [sLowCorner, sHighCorner] before omitting cross-scan.
                (double aL, double bL) = EvaluateCrossScanPoint(sLowCorner, a0, da, b0, b1, blockSlope);
                (double aH, double bH) = EvaluateCrossScanPoint(sHighCorner, a0, da, b0, b1, blockSlope);
                double zL = sampleAb(aL, bL);
                double zH = sampleAb(aH, bH);
                evalCount += 2;
                double maxDev = 0.0;
                for (int p = 1; p <= 3; p++)
                {
                    double f = p * 0.25;
                    (double aP, double bP) = EvaluateCrossScanPoint(sLowCorner + (sSpan * f), a0, da, b0, b1, blockSlope);
                    double zP = sampleAb(aP, bP);
                    evalCount++;
                    double dev = absHeight * Math.Abs(zP - (zL + ((zH - zL) * f)));
                    if (dev > maxDev) maxDev = dev;
                }

                if (maxDev <= 0.25 * localAllow)
                {
                    skipFullScan = true;
                }
            }

            if (!skipFullScan)
            {
                int scanIntervals = Math.Clamp((int)Math.Ceiling(sSpan * texH * 1.5), 16, 256);
                var sVals = new double[scanIntervals + 1];
                var zVals = new double[scanIntervals + 1];
                for (int i = 0; i <= scanIntervals; i++)
                {
                    double s = sLowCorner + ((sSpan * i) / scanIntervals);
                    sVals[i] = s;
                    (double pa, double pb) = EvaluateCrossScanPoint(s, a0, da, b0, b1, blockSlope);
                    zVals[i] = sampleAb(pa, pb);
                }

                evalCount += scanIntervals + 1;

                var locked = new List<int>(32) { 0, scanIntervals };
                double extremumProm = 0.45 * localAllow;
                double dsStep = sSpan / scanIntervals;

                // Place seeds directly at geometrically significant local cross-section crests and troughs.
                for (int i = 1; i < scanIntervals; i++)
                {
                    double d0 = zVals[i] - zVals[i - 1];
                    double d1 = zVals[i + 1] - zVals[i];
                    if ((d0 >= 0.0 && d1 < 0.0) || (d0 > 0.0 && d1 <= 0.0) ||
                        (d0 <= 0.0 && d1 > 0.0) || (d0 < 0.0 && d1 >= 0.0))
                    {
                        double cuspMm = 0.5 * absHeight * Math.Abs(zVals[i - 1] - (2.0 * zVals[i]) + zVals[i + 1]);
                        if (cuspMm > extremumProm)
                        {
                            locked.Add(i);
                            double denom = zVals[i - 1] - (2.0 * zVals[i]) + zVals[i + 1];
                            if (Math.Abs(denom) > 1e-14)
                            {
                                double delta = Math.Clamp(0.5 * (zVals[i - 1] - zVals[i + 1]) / denom, -0.45, 0.45);
                                double sPeak = sVals[i] + (delta * dsStep);
                                if (sPeak > sLowCorner && sPeak < sHighCorner)
                                {
                                    seeds.Add(sPeak);
                                }
                            }
                            else
                            {
                                seeds.Add(sVals[i]);
                            }
                        }
                    }
                }

                locked.Sort();
                int maxSeedBudget = Math.Clamp(budget, 8, 256);
                double seedChordTarget = 0.80 * localAllow;

                var pq = new PriorityQueue<(int Lo, int Hi, int BestIdx), double>();
                void EnqueueWorst(int lo, int hi)
                {
                    if (hi <= lo + 1) return;
                    double zLo = zVals[lo];
                    double dz = zVals[hi] - zLo;
                    double spanIdx = hi - lo;
                    int bestIdx = -1;
                    double bestErr = 0.0;
                    for (int k = lo + 1; k < hi; k++)
                    {
                        double zLin = zLo + (dz * ((k - lo) / spanIdx));
                        double err = absHeight * Math.Abs(zVals[k] - zLin);
                        if (err > bestErr)
                        {
                            bestErr = err;
                            bestIdx = k;
                        }
                    }

                    if (bestIdx > lo && bestErr > seedChordTarget)
                    {
                        pq.Enqueue((lo, hi, bestIdx), -bestErr);
                    }
                }

                for (int i = 0; i + 1 < locked.Count; i++)
                {
                    EnqueueWorst(locked[i], locked[i + 1]);
                }

                int addedSeeds = 0;
                while (pq.Count > 0 && addedSeeds + locked.Count < maxSeedBudget)
                {
                    (int lo, int hi, int bestIdx) = pq.Dequeue();
                    seeds.Add(sVals[bestIdx]);
                    addedSeeds++;
                    EnqueueWorst(lo, bestIdx);
                    EnqueueWorst(bestIdx, hi);
                }
            }
        }

        seeds.Sort();
        var uniqueSeeds = new List<double>(seeds.Count) { seeds[0] };
        for (int i = 1; i < seeds.Count; i++)
        {
            if (seeds[i] - uniqueSeeds[^1] > seedMergeEps)
            {
                uniqueSeeds.Add(seeds[i]);
            }
        }

        return uniqueSeeds;
    }
}
