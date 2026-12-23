using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Progressive region subdivision, constant fast-path and local allowance evaluation.</summary>
internal static class DemandRegionAnalyzer
{
    internal static List<TextureDemandRegion> AnalyzeRegionsProgressive(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double globalBaseAllow,
        DemandConstructionOptions options,
        TextureGeometryDemand.HaloScanScratch scratch,
        ref TextureGeometryDemand.AnalysisStats stats)
    {
        var leaves = new List<TextureDemandRegion>();
        var queue = new PriorityQueue<TextureGeometryDemand.PendingDemandCell, double>();

        EvaluateOrEnqueue(
            index,
            uMin,
            uMax,
            vMin,
            vMax,
            height,
            globalBaseAllow,
            options,
            scratch,
            leaves,
            queue,
            ref stats);

        while (queue.Count > 0)
        {
            TextureGeometryDemand.PendingDemandCell cell = queue.Peek();
            int addedChildren = (cell.SplitU && cell.SplitV) ? 3 : 1;
            if (leaves.Count + queue.Count + addedChildren > options.MaxLeafRegions)
            {
                break;
            }

            queue.Dequeue();
            if (cell.SplitU && cell.SplitV)
            {
                EvaluateOrEnqueue(index, cell.UMin, cell.USplit, cell.VMin, cell.VSplit, height, globalBaseAllow, options, scratch, leaves, queue, ref stats);
                EvaluateOrEnqueue(index, cell.USplit, cell.UMax, cell.VMin, cell.VSplit, height, globalBaseAllow, options, scratch, leaves, queue, ref stats);
                EvaluateOrEnqueue(index, cell.UMin, cell.USplit, cell.VSplit, cell.VMax, height, globalBaseAllow, options, scratch, leaves, queue, ref stats);
                EvaluateOrEnqueue(index, cell.USplit, cell.UMax, cell.VSplit, cell.VMax, height, globalBaseAllow, options, scratch, leaves, queue, ref stats);
            }
            else if (cell.SplitU)
            {
                EvaluateOrEnqueue(index, cell.UMin, cell.USplit, cell.VMin, cell.VMax, height, globalBaseAllow, options, scratch, leaves, queue, ref stats);
                EvaluateOrEnqueue(index, cell.USplit, cell.UMax, cell.VMin, cell.VMax, height, globalBaseAllow, options, scratch, leaves, queue, ref stats);
            }
            else
            {
                EvaluateOrEnqueue(index, cell.UMin, cell.UMax, cell.VMin, cell.VSplit, height, globalBaseAllow, options, scratch, leaves, queue, ref stats);
                EvaluateOrEnqueue(index, cell.UMin, cell.UMax, cell.VSplit, cell.VMax, height, globalBaseAllow, options, scratch, leaves, queue, ref stats);
            }
        }

        // Budget exhausted: honestly emit all remaining queued cells as Uncertified with positive UnresolvedDemandMm.
        while (queue.TryDequeue(out TextureGeometryDemand.PendingDemandCell remaining, out _))
        {
            leaves.Add(new TextureDemandRegion(
                remaining.UMin,
                remaining.UMax,
                remaining.VMin,
                remaining.VMax,
                TextureDemandKind.Uncertified,
                CertifiedBoundMm: double.NaN,
                ObservedResidualMm: remaining.ObservedResidualMm,
                UnresolvedDemandMm: remaining.UnresolvedDemandMm));
        }

        return leaves;
    }

    internal static void EvaluateOrEnqueue(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double globalBaseAllow,
        DemandConstructionOptions options,
        TextureGeometryDemand.HaloScanScratch scratch,
        List<TextureDemandRegion> leaves,
        PriorityQueue<TextureGeometryDemand.PendingDemandCell, double> queue,
        ref TextureGeometryDemand.AnalysisStats stats)
    {
        double absHeight = Math.Abs(height);
        double localAllow = ComputeLocalEffectiveAllowance(index, uMin, uMax, vMin, vMax, absHeight, globalBaseAllow, options);

        // Layer 1: O(1) conservative constant bound via pyramid.
        if (TryCertifyConstant(index, uMin, uMax, vMin, vMax, absHeight, localAllow, ref stats, out TextureDemandRegion constantRegion, out double rangeMm))
        {
            leaves.Add(constantRegion);
            return;
        }

        // Layer 2: O(1) SAT OLS + RMS lower-bound rejection -> exact halo infinity-norm scan only if needed.
        if (TryEvalAffineForSubdivision(
            index,
            uMin,
            uMax,
            vMin,
            vMax,
            height,
            localAllow,
            scratch,
            ref stats,
            out TextureDemandRegion affineRegion,
            out double affineObservedMm,
            out double affineBoundMm,
            out bool hasNonlinearU,
            out bool hasNonlinearV))
        {
            leaves.Add(affineRegion);
            return;
        }

        double texelSpanU = (uMax - uMin) * index.Width;
        double texelSpanV = (vMax - vMin) * index.Height;
        bool canSplitU = texelSpanU > options.MinSubTexelSpan;
        bool canSplitV = texelSpanV > options.MinSubTexelSpan;

        double centerU = 0.0;
        double centerV = 0.0;
        bool hasInteriorCenterU = texelSpanU <= 1.5 && hasNonlinearU && TryFindSplitTexelCenter(uMin, uMax, index.Width, out centerU);
        bool hasInteriorCenterV = texelSpanV <= 1.5 && hasNonlinearV && TryFindSplitTexelCenter(vMin, vMax, index.Height, out centerV);

        double observedResidualMm = affineObservedMm;
        double unresolvedDemandMm = Math.Max(1e-12, Math.Max(observedResidualMm, Math.Min(affineBoundMm, rangeMm)));
        bool splitUHint = hasNonlinearU;
        bool splitVHint = hasNonlinearV;

        // Layer 2b: Exact clamped (3, 3) Catmull-Rom Bernstein bound on a single smooth sub-texel patch.
        if (!hasInteriorCenterU && !hasInteriorCenterV &&
            DemandHaloCertificateEvaluator.TryResolveSinglePatchCell(index.Field, index, uMin, uMax, vMin, vMax, out long ix0, out long iy0, out double a0, out double a1, out double b0, out double b1))
        {
            LocalPolynomialCertificate polyCert = DemandBernsteinEvaluator.EvaluateLocalPolynomialBernstein(
                index.Field,
                uMin,
                uMax,
                vMin,
                vMax,
                ix0,
                iy0,
                a0,
                a1,
                b0,
                b1,
                height,
                localAllow,
                ref stats.TextureSampleEvaluations);

            if (polyCert.Certified)
            {
                leaves.Add(new TextureDemandRegion(
                    uMin,
                    uMax,
                    vMin,
                    vMax,
                    TextureDemandKind.LocalPolynomial,
                    CertifiedBoundMm: polyCert.BoundMm,
                    ObservedResidualMm: polyCert.ObservedResidualMm,
                    UnresolvedDemandMm: 0.0));
                return;
            }

            observedResidualMm = polyCert.ObservedResidualMm;
            unresolvedDemandMm = Math.Max(1e-12, Math.Max(observedResidualMm, polyCert.BoundMm));
            splitUHint = polyCert.NeedSplitU;
            splitVHint = polyCert.NeedSplitV;

            if ((splitUHint && !canSplitU && !splitVHint) || (splitVHint && !canSplitV && !splitUHint))
            {
                leaves.Add(new TextureDemandRegion(
                    uMin,
                    uMax,
                    vMin,
                    vMax,
                    TextureDemandKind.Uncertified,
                    CertifiedBoundMm: double.NaN,
                    ObservedResidualMm: observedResidualMm,
                    UnresolvedDemandMm: unresolvedDemandMm));
                return;
            }
        }

        if (!canSplitU && !canSplitV)
        {
            leaves.Add(new TextureDemandRegion(
                uMin,
                uMax,
                vMin,
                vMax,
                TextureDemandKind.Uncertified,
                CertifiedBoundMm: double.NaN,
                ObservedResidualMm: observedResidualMm,
                UnresolvedDemandMm: unresolvedDemandMm));
            return;
        }

        bool doSplitU = canSplitU && (hasInteriorCenterU || splitUHint);
        bool doSplitV = canSplitV && (hasInteriorCenterV || splitVHint);
        if (!doSplitU && !doSplitV)
        {
            leaves.Add(new TextureDemandRegion(
                uMin,
                uMax,
                vMin,
                vMax,
                TextureDemandKind.Uncertified,
                CertifiedBoundMm: double.NaN,
                ObservedResidualMm: observedResidualMm,
                UnresolvedDemandMm: unresolvedDemandMm));
            return;
        }

        if (doSplitU && doSplitV && !hasInteriorCenterU && !hasInteriorCenterV)
        {
            if (texelSpanU > 2.5 * texelSpanV)
            {
                doSplitV = false;
            }
            else if (texelSpanV > 2.5 * texelSpanU)
            {
                doSplitU = false;
            }
        }

        double uSplit = hasInteriorCenterU ? centerU : 0.5 * (uMin + uMax);
        double vSplit = hasInteriorCenterV ? centerV : 0.5 * (vMin + vMax);
        double texelArea = Math.Max(1e-12, texelSpanU * texelSpanV);
        double priority = -(unresolvedDemandMm * Math.Sqrt(texelArea));

        queue.Enqueue(
            new TextureGeometryDemand.PendingDemandCell(
                uMin,
                uMax,
                vMin,
                vMax,
                localAllow,
                observedResidualMm,
                unresolvedDemandMm,
                doSplitU,
                doSplitV,
                uSplit,
                vSplit),
            priority);
    }

    /// <summary>
    /// Pre-index gate for callers that would otherwise build a <see cref="DemandFieldIndex"/> just to reach the
    /// existing root constant short-circuit. Delegates to <see cref="TryFastCertifyConstantBeforeIndex"/> so the
    /// dilated domain, the multi-tile / single-tile rule and the high-amplitude cropped limit have one owner.
    /// </summary>
    internal static bool CanFastCertifyConstantBeforeIndex(
        TextureField field,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double absHeight,
        double errorAllowanceMm,
        DemandConstructionOptions options)
    {
        bool spansMultipleTiles = (uMax - uMin) > 1.0 + 1e-12 || (vMax - vMin) > 1.0 + 1e-12;
        TextureGeometryDemand.AnalysisStats unused = default;
        return TryFastCertifyConstantBeforeIndex(
            field, uMin, uMax, vMin, vMax, absHeight, errorAllowanceMm, options, spansMultipleTiles, ref unused, out _);
    }

    internal static bool TryFastCertifyConstantBeforeIndex(
        TextureField field,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double absHeight,
        double errorAllowanceMm,
        DemandConstructionOptions options,
        bool spansMultipleTiles,
        ref TextureGeometryDemand.AnalysisStats stats,
        out TextureDemandRegion region)
    {
        double epsU = 1e-12 * Math.Max(1.0, Math.Max(Math.Abs(uMin), Math.Abs(uMax)));
        double epsV = 1e-12 * Math.Max(1.0, Math.Max(Math.Abs(vMin), Math.Abs(vMax)));
        field.SampleRepeatRangeExact(uMin - epsU, uMax + epsU, vMin - epsV, vMax + epsV, out double minS, out double maxS, out _);
        double rangeMm = absHeight * Math.Max(0.0, maxS - minS);

        if (rangeMm == 0.0)
        {
            stats.PyramidQueries++;
            region = new TextureDemandRegion(uMin, uMax, vMin, vMax, TextureDemandKind.Constant, 0.0, 0.0, 0.0);
            return true;
        }

        if (rangeMm <= errorAllowanceMm)
        {
            double globalAmp = field.GlobalAmplitude;
            double globalBaseAllow = DemandFieldIndex.ComputeGlobalBaseAllowance(
                globalAmp,
                absHeight,
                errorAllowanceMm,
                options.RelativeFeatureAllowanceFraction);

            bool guaranteedCertified = spansMultipleTiles
                ? rangeMm <= globalBaseAllow
                : (globalAmp <= DemandFieldIndex.MinSignificantVariation
                    ? rangeMm <= globalBaseAllow
                    : rangeMm <= Math.Min(globalBaseAllow, DemandFieldIndex.MinSignificantVariation * absHeight));

            if (guaranteedCertified)
            {
                stats.PyramidQueries++;
                region = new TextureDemandRegion(uMin, uMax, vMin, vMax, TextureDemandKind.Constant, rangeMm, rangeMm, 0.0);
                return true;
            }
        }

        region = default;
        return false;
    }

    internal static double ComputeLocalEffectiveAllowance(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double absHeight,
        double globalBaseAllow,
        DemandConstructionOptions options) =>
        index.ComputeLocalEffectiveAllowance(
            uMin,
            uMax,
            vMin,
            vMax,
            absHeight,
            globalBaseAllow,
            options.RelativeFeatureAllowanceFraction);

    internal static bool TryCertifyConstant(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double absHeight,
        double localAllowanceMm,
        ref TextureGeometryDemand.AnalysisStats stats,
        out TextureDemandRegion region,
        out double rangeMm)
    {
        stats.PyramidQueries++;
        double epsU = 1e-12 * Math.Max(1.0, Math.Max(Math.Abs(uMin), Math.Abs(uMax)));
        double epsV = 1e-12 * Math.Max(1.0, Math.Max(Math.Abs(vMin), Math.Abs(vMax)));
        index.Field.SampleRepeatRangeExact(uMin - epsU, uMax + epsU, vMin - epsV, vMax + epsV, out double minS, out double maxS, out _);
        double range = Math.Max(0.0, maxS - minS);
        rangeMm = absHeight * range;
        if (rangeMm <= localAllowanceMm)
        {
            region = new TextureDemandRegion(uMin, uMax, vMin, vMax, TextureDemandKind.Constant, rangeMm, rangeMm, 0.0);
            return true;
        }

        region = default;
        return false;
    }

    internal static bool TryCertifyConstant(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double absHeight,
        double localAllowanceMm,
        ref TextureGeometryDemand.AnalysisStats stats,
        out TextureDemandRegion region) =>
        TryCertifyConstant(index, uMin, uMax, vMin, vMax, absHeight, localAllowanceMm, ref stats, out region, out _);

    internal static bool TryEvalAffineForSubdivision(
        DemandFieldIndex index,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double height,
        double localAllowanceMm,
        TextureGeometryDemand.HaloScanScratch scratch,
        ref TextureGeometryDemand.AnalysisStats stats,
        out TextureDemandRegion region,
        out double observedResidualMm,
        out double boundMm,
        out bool hasNonlinearU,
        out bool hasNonlinearV)
    {
        region = default;
        observedResidualMm = 0.0;
        boundMm = double.PositiveInfinity;
        hasNonlinearU = true;
        hasNonlinearV = true;

        ResolveHaloIndices(index.Width, index.Height, uMin, uMax, vMin, vMax, out long ixLo, out long ixHi, out long iyLo, out long iyHi);
        long nx = ixHi - ixLo + 1L;
        long ny = iyHi - iyLo + 1L;
        // Multi-period non-constant regions cannot be affine across wrap transitions; subdivide first.
        if (nx > (2L * index.Width) + 4L || ny > (2L * index.Height) + 4L || nx * ny > 1_000_000L)
        {
            return false;
        }

        stats.AffineResidualChecks++;
        AffineHaloCertificate cert = DemandHaloCertificateEvaluator.EvaluateAffineHaloIndexed(
            index,
            uMin,
            uMax,
            vMin,
            vMax,
            height,
            localAllowanceMm,
            scratch,
            out hasNonlinearU,
            out hasNonlinearV);

        if (cert.HaloTexelsScanned > stats.MaxTexelsScanned)
        {
            stats.MaxTexelsScanned = cert.HaloTexelsScanned;
        }

        stats.TotalHaloTexelsScanned += cert.HaloTexelsScanned;
        observedResidualMm = Math.Abs(height) * cert.Residual;
        boundMm = cert.BoundMm;

        if (cert.Certified)
        {
            region = new TextureDemandRegion(uMin, uMax, vMin, vMax, TextureDemandKind.Affine, cert.BoundMm, observedResidualMm, 0.0);
            return true;
        }

        return false;
    }



    internal static void ResolveHaloIndices(
        int width,
        int height,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        out long ixLo,
        out long ixHi,
        out long iyLo,
        out long iyHi)
    {
        double epsU = 1e-11 * Math.Max(1.0, Math.Max(Math.Abs(uMin), Math.Abs(uMax)) * width);
        double epsV = 1e-11 * Math.Max(1.0, Math.Max(Math.Abs(vMin), Math.Abs(vMax)) * height);
        ixLo = (long)Math.Floor((uMin * width) - 0.5 - epsU) - 1L;
        ixHi = (long)Math.Floor((uMax * width) - 0.5 + epsU) + 2L;
        iyLo = (long)Math.Floor((vMin * height) - 0.5 - epsV) - 1L;
        iyHi = (long)Math.Floor((vMax * height) - 0.5 + epsV) + 2L;
    }

    internal static bool TryFindSplitTexelCenter(double minCoord, double maxCoord, int dimension, out double centerCoord)
    {
        double eps = 1e-9 / dimension;
        long kStart = (long)Math.Ceiling(((minCoord + eps) * dimension) - 0.5);
        long kEnd = (long)Math.Floor(((maxCoord - eps) * dimension) - 0.5);
        if (kEnd < kStart)
        {
            centerCoord = 0.0;
            return false;
        }

        double mid = 0.5 * (minCoord + maxCoord);
        double best = 0.0;
        double bestDist = double.PositiveInfinity;
        for (long k = kStart; k <= kEnd; k++)
        {
            double candidate = (k + 0.5) / dimension;
            if (candidate <= minCoord + eps || candidate >= maxCoord - eps)
            {
                continue;
            }

            double dist = Math.Abs(candidate - mid);
            if (dist < bestDist)
            {
                bestDist = dist;
                best = candidate;
            }
        }

        if (!double.IsFinite(bestDist))
        {
            centerCoord = 0.0;
            return false;
        }

        centerCoord = best;
        return true;
    }

    internal static double Cross2D((double U, double V) a, (double U, double V) b, (double U, double V) c) =>
        ((b.U - a.U) * (c.V - a.V)) - ((b.V - a.V) * (c.U - a.U));

    internal static double Lerp(double first, double second, double amount) =>
        first + ((second - first) * amount);

    internal static bool IsMergeableCertified(TextureDemandRegion r) =>
        r.Kind == TextureDemandKind.Constant || r.Kind == TextureDemandKind.Affine;

    internal static bool ApproxEqual(double a, double b) =>
        Math.Abs(a - b) <= TextureGeometryDemand.CoordClusterTolerance * Math.Max(1.0, Math.Max(Math.Abs(a), Math.Abs(b)));

    internal static int WrapIndex(long index, int length)
    {
        long wrapped = index % length;
        return (int)(wrapped < 0 ? wrapped + length : wrapped);
    }
}
