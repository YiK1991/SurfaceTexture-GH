using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Seed pruning, clipped chain construction and strip error refinement.</summary>
internal static class DirectionalStraightSeedRefiner
{
    internal static double[] RefineAndPruneStraightSeeds(
        List<double> initialSeeds,
        double a0,
        double a1,
        double da,
        double b0,
        double b1,
        double blockSlope,
        int texH,
        double absHeight,
        double crossTarget,
        double pruneTarget,
        double minCrossGap,
        int maxCurveCap,
        int maxResidualOps,
        SampleAbDelegate sampleAb,
        ref DirectionalTensorGrid.DirectionalBuildStats stats)
    {
        var seeds = new List<double>(initialSeeds);
        double q13Threshold = 0.75 / Math.Max(1, texH);

        double MeasureStraightPairErr(double sLow, double sHigh, bool clampLowToB0, bool clampHighToB1, out double maxGap, ref int evals)
        {
            maxGap = 0.0;
            Span<double> bp = stackalloc double[6];
            int bpCount = 0;
            bp[bpCount++] = a0;
            bp[bpCount++] = a1;

            void TryAddHit(double s, bool boundaryFixed, Span<double> buf, ref int count)
            {
                if (boundaryFixed || Math.Abs(blockSlope) <= 1e-12) return;
                double aHit0 = a0 + ((b0 - s) / blockSlope);
                double aHit1 = a0 + ((b1 - s) / blockSlope);
                if (aHit0 > a0 + (1e-9 * da) && aHit0 < a1 - (1e-9 * da)) buf[count++] = aHit0;
                if (aHit1 > a0 + (1e-9 * da) && aHit1 < a1 - (1e-9 * da)) buf[count++] = aHit1;
            }

            TryAddHit(sLow, clampLowToB0, bp, ref bpCount);
            TryAddHit(sHigh, clampHighToB1, bp, ref bpCount);
            bp[..bpCount].Sort();

            int uCount = 1;
            for (int i = 1; i < bpCount; i++)
            {
                if (bp[i] - bp[uCount - 1] > 1e-11 * da) bp[uCount++] = bp[i];
            }

            double maxErr = 0.0;
            double prevLo = clampLowToB0 ? b0 : Math.Clamp(sLow + (blockSlope * (bp[0] - a0)), b0, b1);
            double prevHi = clampHighToB1 ? b1 : Math.Clamp(sHigh + (blockSlope * (bp[0] - a0)), b0, b1);
            double prevZLo = sampleAb(bp[0], prevLo);
            double prevZHi = sampleAb(bp[0], prevHi);
            evals += 2;

            for (int i = 0; i < uCount; i++)
            {
                double a = bp[i];
                double vLo = i == 0 ? prevLo : (clampLowToB0 ? b0 : Math.Clamp(sLow + (blockSlope * (a - a0)), b0, b1));
                double vHi = i == 0 ? prevHi : (clampHighToB1 ? b1 : Math.Clamp(sHigh + (blockSlope * (a - a0)), b0, b1));
                double zLo = i == 0 ? prevZLo : sampleAb(a, vLo);
                double zHi = i == 0 ? prevZHi : sampleAb(a, vHi);
                if (i > 0) evals += 2;

                double gap = vHi - vLo;
                if (gap > maxGap) maxGap = gap;

                if (gap > 1e-13)
                {
                    double zMid = sampleAb(a, vLo + (0.50 * gap));
                    evals++;
                    double err = absHeight * Math.Abs(zMid - (0.5 * (zLo + zHi)));
                    if (err > maxErr) maxErr = err;

                    if (gap > q13Threshold)
                    {
                        double zQ1 = sampleAb(a, vLo + (0.25 * gap));
                        double zQ3 = sampleAb(a, vLo + (0.75 * gap));
                        evals += 2;
                        err = absHeight * Math.Max(Math.Abs(zQ1 - (zLo + (0.25 * (zHi - zLo)))), Math.Abs(zQ3 - (zLo + (0.75 * (zHi - zLo)))));
                        if (err > maxErr) maxErr = err;
                    }
                }

                if (i > 0)
                {
                    double segSpan = a - bp[i - 1];
                    int nSub = Math.Clamp((int)Math.Ceiling((segSpan / Math.Max(1e-12, da)) * 6.0), 1, 6);
                    for (int sub = 0; sub < nSub; sub++)
                    {
                        double subA0 = bp[i - 1] + ((segSpan * sub) / nSub);
                        double subA1 = bp[i - 1] + ((segSpan * (sub + 1)) / nSub);
                        double aMid = 0.5 * (subA0 + subA1);
                        double sLo0 = clampLowToB0 ? b0 : Math.Clamp(sLow + (blockSlope * (subA0 - a0)), b0, b1);
                        double sHi0 = clampHighToB1 ? b1 : Math.Clamp(sHigh + (blockSlope * (subA0 - a0)), b0, b1);
                        double sLo1 = clampLowToB0 ? b0 : Math.Clamp(sLow + (blockSlope * (subA1 - a0)), b0, b1);
                        double sHi1 = clampHighToB1 ? b1 : Math.Clamp(sHigh + (blockSlope * (subA1 - a0)), b0, b1);
                        double zSLo0 = (sub == 0) ? prevZLo : sampleAb(subA0, sLo0);
                        double zSHi0 = (sub == 0) ? prevZHi : sampleAb(subA0, sHi0);
                        double zSLo1 = (sub + 1 == nSub) ? zLo : sampleAb(subA1, sLo1);
                        double zSHi1 = (sub + 1 == nSub) ? zHi : sampleAb(subA1, sHi1);
                        if (sub > 0) evals += 2;
                        if (sub + 1 < nSub) evals += 2;

                        double mLo = 0.5 * (sLo0 + sLo1);
                        double mHi = 0.5 * (sHi0 + sHi1);
                        if (mHi - mLo > 1e-13)
                        {
                            double zQC = sampleAb(aMid, 0.5 * (mLo + mHi));
                            double zD1 = sampleAb(aMid, 0.5 * (sLo0 + sHi1));
                            double zD2 = sampleAb(aMid, 0.5 * (sHi0 + sLo1));
                            evals += 3;
                            double quadErr = absHeight * Math.Max(
                                Math.Abs(zQC - (0.25 * (zSLo0 + zSHi0 + zSLo1 + zSHi1))),
                                Math.Max(
                                    Math.Abs(zD1 - (0.5 * (zSLo0 + zSHi1))),
                                    Math.Abs(zD2 - (0.5 * (zSHi0 + zSLo1)))));
                            if (quadErr > maxErr) maxErr = quadErr;
                        }
                    }
                }

                prevLo = vLo;
                prevHi = vHi;
                prevZLo = zLo;
                prevZHi = zHi;
            }

            return maxErr;
        }

        var cleanStrips = new List<bool>(Math.Max(0, seeds.Count - 1));
        for (int k = 0; k + 1 < seeds.Count; k++) cleanStrips.Add(false);

        for (int round = 0; round < 6 && stats.ResidualRefinementOps < maxResidualOps; round++)
        {
            var nextSeeds = new List<double>(Math.Min(seeds.Count * 2, maxCurveCap)) { seeds[0] };
            var nextClean = new List<bool>(Math.Min(seeds.Count * 2, maxCurveCap));
            bool inserted = false;

            for (int k = 0; k + 1 < seeds.Count; k++)
            {
                if (cleanStrips[k])
                {
                    nextSeeds.Add(seeds[k + 1]);
                    nextClean.Add(true);
                    continue;
                }

                double err = MeasureStraightPairErr(seeds[k], seeds[k + 1], k == 0, k + 1 == seeds.Count - 1, out double maxGap, ref stats.SampleEvaluations);
                if (err > crossTarget &&
                    maxGap > minCrossGap &&
                    nextSeeds.Count + (seeds.Count - k) < maxCurveCap &&
                    stats.ResidualRefinementOps < maxResidualOps)
                {
                    nextSeeds.Add(0.5 * (seeds[k] + seeds[k + 1]));
                    nextClean.Add(false);
                    nextClean.Add(false);
                    stats.ResidualRefinementOps++;
                    inserted = true;
                }
                else
                {
                    nextClean.Add(true);
                }

                nextSeeds.Add(seeds[k + 1]);
            }

            seeds = nextSeeds;
            cleanStrips = nextClean;
            if (!inserted) break;
        }

        int idx = 1;
        while (idx + 1 < seeds.Count)
        {
            double sCur = seeds[idx];
            // Never prune exact corner boundary seeds when non-horizontal slope exits adjacent edges.
            if (Math.Abs(blockSlope) > 1e-12 &&
                (Math.Abs(sCur - b0) <= 1e-9 || Math.Abs(sCur - b1) <= 1e-9 ||
                 Math.Abs(sCur - (b0 - (blockSlope * da))) <= 1e-9 || Math.Abs(sCur - (b1 - (blockSlope * da))) <= 1e-9))
            {
                idx++;
                continue;
            }

            double errWithout = MeasureStraightPairErr(seeds[idx - 1], seeds[idx + 1], idx - 1 == 0, idx + 1 == seeds.Count - 1, out _, ref stats.SampleEvaluations);
            if (errWithout <= pruneTarget)
            {
                seeds.RemoveAt(idx);
                continue;
            }

            idx++;
        }

        return seeds.ToArray();
    }

    internal static List<(double A, double B)> BuildClippedStraightChain(
        double s,
        double a0,
        double a1,
        double da,
        double b0,
        double b1,
        double blockSlope,
        double pinchEps)
    {
        static double SnapB(double b, double lo, double hi, double eps) =>
            b <= lo + eps ? lo : (b >= hi - eps ? hi : b);

        var chain = new List<(double A, double B)>(4)
        {
            (a0, SnapB(s, b0, b1, pinchEps)),
        };

        if (Math.Abs(blockSlope) > 1e-12)
        {
            double aHit0 = a0 + ((b0 - s) / blockSlope);
            double aHit1 = a0 + ((b1 - s) / blockSlope);
            if (aHit0 > a0 + (1e-9 * da) && aHit0 < a1 - (1e-9 * da) &&
                aHit1 > a0 + (1e-9 * da) && aHit1 < a1 - (1e-9 * da))
            {
                if (aHit0 < aHit1)
                {
                    chain.Add((aHit0, b0));
                    chain.Add((aHit1, b1));
                }
                else
                {
                    chain.Add((aHit1, b1));
                    chain.Add((aHit0, b0));
                }
            }
            else if (aHit0 > a0 + (1e-9 * da) && aHit0 < a1 - (1e-9 * da))
            {
                chain.Add((aHit0, b0));
            }
            else if (aHit1 > a0 + (1e-9 * da) && aHit1 < a1 - (1e-9 * da))
            {
                chain.Add((aHit1, b1));
            }
        }

        chain.Add((a1, SnapB(s + (blockSlope * da), b0, b1, pinchEps)));
        return chain;
    }

    internal static void EnforceSimplifiedOrderingAndWeld(
        List<List<(double A, double B)>> chains,
        double b0,
        double b1,
        double pinchEps)
    {
        if (chains.Count < 2) return;
        for (int k = 1; k + 1 < chains.Count; k++)
        {
            List<(double A, double B)> lo = chains[k - 1];
            List<(double A, double B)> cur = chains[k];
            for (int i = 0; i < cur.Count; i++)
            {
                (double a, double b) = cur[i];
                double bLo = DirectionalStripEmitter.EvalPiecewiseLinear(lo, a);
                double clamped = Math.Clamp(Math.Max(bLo, b), b0, b1);
                if (clamped - bLo <= pinchEps) clamped = bLo;
                else if (b1 - clamped <= pinchEps) clamped = b1;
                cur[i] = (a, clamped);
            }
        }
    }

    internal delegate double SampleAbDelegate(double a, double b);

    internal static void RefineSimplifiedStripsAgainstError(
        List<List<(double A, double B)>> simplifiedCurves,
        double b0,
        double b1,
        double pinchEps,
        double minStationStep,
        double absHeight,
        double localAllow,
        int maxPasses,
        int maxResidualRefinementOps,
        SampleAbDelegate sampleAb,
        ref int evalCount,
        ref int residualRefinementOps)
    {
        double target = localAllow;
        var chainZs = new List<List<double>>(simplifiedCurves.Count);
        for (int k = 0; k < simplifiedCurves.Count; k++)
        {
            List<(double A, double B)> ch = simplifiedCurves[k];
            var zs = new List<double>(ch.Count);
            for (int v = 0; v < ch.Count; v++)
            {
                zs.Add(sampleAb(ch[v].A, ch[v].B));
            }

            evalCount += ch.Count;
            chainZs.Add(zs);
        }

        for (int pass = 0; pass < maxPasses && residualRefinementOps < maxResidualRefinementOps; pass++)
        {
            bool changed = false;

            for (int k = 0; k + 1 < simplifiedCurves.Count && residualRefinementOps < maxResidualRefinementOps; k++)
            {
                List<(double A, double B)> lowChain = simplifiedCurves[k];
                List<(double A, double B)> highChain = simplifiedCurves[k + 1];
                List<double> lowZs = chainZs[k];
                List<double> highZs = chainZs[k + 1];

                int i = 0;
                int j = 0;
                int added = 0;

                while ((i + 1 < lowChain.Count || j + 1 < highChain.Count) &&
                       added < 12 &&
                       residualRefinementOps < maxResidualRefinementOps)
                {
                    (double A, double B) lCur = lowChain[i];
                    (double A, double B) hCur = highChain[j];

                    bool advanceLow;
                    if (i + 1 >= lowChain.Count)
                    {
                        advanceLow = false;
                    }
                    else if (j + 1 >= highChain.Count)
                    {
                        advanceLow = true;
                    }
                    else
                    {
                        advanceLow = lowChain[i + 1].A <= highChain[j + 1].A;
                    }

                    (double A, double B) v0 = lCur;
                    double z0 = lowZs[i];
                    (double A, double B) v1 = advanceLow ? lowChain[i + 1] : highChain[j + 1];
                    double z1 = advanceLow ? lowZs[i + 1] : highZs[j + 1];
                    (double A, double B) v2 = advanceLow ? hCur : lCur;
                    double z2 = advanceLow ? highZs[j] : lowZs[i];

                    // Compute sample error at 4 interior/edge points of triangle (v0, v1, v2), reusing cached vertex heights.
                    double cA = (v0.A + v1.A + v2.A) / 3.0;
                    double cB = (v0.B + v1.B + v2.B) / 3.0;
                    double m01A = 0.5 * (v0.A + v1.A);
                    double m01B = 0.5 * (v0.B + v1.B);
                    double m12A = 0.5 * (v1.A + v2.A);
                    double m12B = 0.5 * (v1.B + v2.B);
                    double m20A = 0.5 * (v2.A + v0.A);
                    double m20B = 0.5 * (v2.B + v0.B);

                    double eC = Math.Abs(sampleAb(cA, cB) - ((z0 + z1 + z2) / 3.0));
                    double e01 = Math.Abs(sampleAb(m01A, m01B) - (0.5 * (z0 + z1)));
                    double e12 = Math.Abs(sampleAb(m12A, m12B) - (0.5 * (z1 + z2)));
                    double e20 = Math.Abs(sampleAb(m20A, m20B) - (0.5 * (z2 + z0)));
                    evalCount += 4;

                    double triErrMm = absHeight * Math.Max(Math.Max(eC, e01), Math.Max(e12, e20));
                    if (triErrMm > target)
                    {
                        if (advanceLow && lowChain[i + 1].A - lowChain[i].A > minStationStep)
                        {
                            double aPrev = lowChain[i].A;
                            double bPrev = lowChain[i].B;
                            double aNext = lowChain[i + 1].A;
                            double bNext = lowChain[i + 1].B;
                            double aMid = 0.5 * (aPrev + aNext);
                            double bMid = Math.Clamp(DirectionalStripEmitter.EvalPiecewiseLinear(lowChain, aMid), b0, b1);
                            List<(double A, double B)>? loNeighbor = k > 0 ? simplifiedCurves[k - 1] : null;
                            if (SegmentClearsNeighbors(aPrev, bPrev, aMid, bMid, loNeighbor, highChain, b0, b1, pinchEps) &&
                                SegmentClearsNeighbors(aMid, bMid, aNext, bNext, loNeighbor, highChain, b0, b1, pinchEps))
                            {
                                lowChain.Insert(i + 1, (aMid, bMid));
                                lowZs.Insert(i + 1, sampleAb(aMid, bMid));
                                evalCount++;
                                added++;
                                residualRefinementOps++;
                                changed = true;
                                continue;
                            }
                        }
                        else if (!advanceLow && highChain[j + 1].A - highChain[j].A > minStationStep)
                        {
                            double aPrev = highChain[j].A;
                            double bPrev = highChain[j].B;
                            double aNext = highChain[j + 1].A;
                            double bNext = highChain[j + 1].B;
                            double aMid = 0.5 * (aPrev + aNext);
                            double bMid = Math.Clamp(DirectionalStripEmitter.EvalPiecewiseLinear(highChain, aMid), b0, b1);
                            List<(double A, double B)>? hiNeighbor = k + 2 < simplifiedCurves.Count ? simplifiedCurves[k + 2] : null;
                            if (SegmentClearsNeighbors(aPrev, bPrev, aMid, bMid, lowChain, hiNeighbor, b0, b1, pinchEps) &&
                                SegmentClearsNeighbors(aMid, bMid, aNext, bNext, lowChain, hiNeighbor, b0, b1, pinchEps))
                            {
                                highChain.Insert(j + 1, (aMid, bMid));
                                highZs.Insert(j + 1, sampleAb(aMid, bMid));
                                evalCount++;
                                added++;
                                residualRefinementOps++;
                                changed = true;
                                continue;
                            }
                        }
                    }

                    if (advanceLow) i++;
                    else j++;
                }
            }

            if (!changed)
            {
                break;
            }
        }
    }

    private static bool SegmentClearsNeighbors(
        double aS,
        double bS,
        double aE,
        double bE,
        List<(double A, double B)>? lowerChain,
        List<(double A, double B)>? upperChain,
        double b0,
        double b1,
        double clearance)
    {
        if (bS < b0 - 1e-13 || bS > b1 + 1e-13 || bE < b0 - 1e-13 || bE > b1 + 1e-13)
        {
            return false;
        }

        double spanA = aE - aS;
        if (lowerChain is not null)
        {
            if (bE < DirectionalStripEmitter.EvalPiecewiseLinear(lowerChain, aE) + clearance ||
                bS < DirectionalStripEmitter.EvalPiecewiseLinear(lowerChain, aS) + clearance)
            {
                return false;
            }

            if (spanA > 1e-15)
            {
                for (int i = 0; i < lowerChain.Count; i++)
                {
                    (double la, double lb) = lowerChain[i];
                    if (la <= aS + 1e-13 || la >= aE - 1e-13) continue;
                    double bSeg = bS + ((bE - bS) * ((la - aS) / spanA));
                    if (bSeg <= lb + clearance)
                    {
                        return false;
                    }
                }
            }
        }
        else if (bE < b0 + clearance || bS < b0 + clearance)
        {
            return false;
        }

        if (upperChain is not null)
        {
            if (bE > DirectionalStripEmitter.EvalPiecewiseLinear(upperChain, aE) - clearance ||
                bS > DirectionalStripEmitter.EvalPiecewiseLinear(upperChain, aS) - clearance)
            {
                return false;
            }

            if (spanA > 1e-15)
            {
                for (int i = 0; i < upperChain.Count; i++)
                {
                    (double ua, double ub) = upperChain[i];
                    if (ua <= aS + 1e-13 || ua >= aE - 1e-13) continue;
                    double bSeg = bS + ((bE - bS) * ((ua - aS) / spanA));
                    if (bSeg >= ub - clearance)
                    {
                        return false;
                    }
                }
            }
        }
        else if (bE > b1 - clearance || bS > b1 - clearance)
        {
            return false;
        }

        return true;
    }
}
