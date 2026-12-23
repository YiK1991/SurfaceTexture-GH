using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Pinch-vertex synchronization and strip polygon emission.</summary>
internal static class DirectionalStripEmitter
{
    internal static void SynchronizePinchVerticesAcrossChains(
        List<List<(double A, double B)>> chains,
        double b0,
        double b1)
    {
        if (chains.Count < 2)
        {
            return;
        }

        const double kissTol = DirectionalTensorGrid.CoordClusterTolerance * 2.0;
        for (int pass = 0; pass < 3; pass++)
        {
            bool changed = false;
            for (int k = 0; k + 1 < chains.Count; k++)
            {
                List<(double A, double B)> lowChain = chains[k];
                List<(double A, double B)> highChain = chains[k + 1];

                // Ensure any vertex on highChain kissing lowChain exists identically on lowChain (and vice versa).
                for (int i = 0; i < highChain.Count; i++)
                {
                    (double a, double bH) = highChain[i];
                    double bL = EvalPiecewiseLinear(lowChain, a);
                    if (Math.Abs(bH - bL) <= kissTol)
                    {
                        double weldedB = k == 0 ? b0 : (k + 1 == chains.Count - 1 ? b1 : bL);
                        highChain[i] = (a, weldedB);
                        if (EnsureChainVertex(lowChain, a, weldedB))
                        {
                            changed = true;
                        }
                    }
                }

                for (int i = 0; i < lowChain.Count; i++)
                {
                    (double a, double bL) = lowChain[i];
                    double bH = EvalPiecewiseLinear(highChain, a);
                    if (Math.Abs(bH - bL) <= kissTol)
                    {
                        double weldedB = k == 0 ? b0 : (k + 1 == chains.Count - 1 ? b1 : bL);
                        lowChain[i] = (a, weldedB);
                        if (EnsureChainVertex(highChain, a, weldedB))
                        {
                            changed = true;
                        }
                    }
                }
            }

            if (!changed)
            {
                break;
            }
        }
    }

    private static bool EnsureChainVertex(List<(double A, double B)> chain, double a, double b)
    {
        int lo = 0;
        int hi = chain.Count;
        while (lo < hi)
        {
            int mid = lo + ((hi - lo) >> 1);
            if (chain[mid].A < a - 1e-13) lo = mid + 1;
            else hi = mid;
        }

        if (lo < chain.Count && Math.Abs(chain[lo].A - a) <= 1e-13)
        {
            if (chain[lo].B != b)
            {
                chain[lo] = (chain[lo].A, b);
                return true;
            }

            return false;
        }

        if (lo > 0 && Math.Abs(chain[lo - 1].A - a) <= 1e-13)
        {
            if (chain[lo - 1].B != b)
            {
                chain[lo - 1] = (chain[lo - 1].A, b);
                return true;
            }

            return false;
        }

        chain.Insert(lo, (a, b));
        return true;
    }

    internal static void EmitStripPolygonsBetweenCurves(
        List<(double A, double B)> lowChain,
        List<(double A, double B)> highChain,
        double signedHeight,
        double pinchEps,
        bool horizontalMode,
        double absHeight,
        double localAllow,
        DemandFieldIndex index,
        DirectionalStraightSeedRefiner.SampleAbDelegate sampleAb,
        List<DirectionalTensorGrid.BlockPolygon> polygons,
        ref DirectionalTensorGrid.DirectionalBuildStats stats)
    {
        var aCoords = new List<double>(lowChain.Count + highChain.Count);
        for (int i = 0; i < lowChain.Count; i++) aCoords.Add(lowChain[i].A);
        for (int i = 0; i < highChain.Count; i++) aCoords.Add(highChain[i].A);
        aCoords.Sort();

        var stations = new List<double>(aCoords.Count) { aCoords[0] };
        for (int i = 1; i < aCoords.Count; i++)
        {
            if (aCoords[i] - stations[^1] > 1e-13)
            {
                stations.Add(aCoords[i]);
            }
        }

        // Only skip/collapse segments that were genuinely welded identically (gap <= ExactPinchTol << CoordClusterTolerance),
        // never unwelded narrow bands where skipping would punch open interior holes.
        const double ExactPinchTol = 1e-12;
        int segStart = 0;
        while (segStart < stations.Count - 1)
        {
            double aMidFirst = 0.5 * (stations[segStart] + stations[segStart + 1]);
            double gapFirst = EvalPiecewiseLinear(highChain, aMidFirst) - EvalPiecewiseLinear(lowChain, aMidFirst);
            if (gapFirst <= ExactPinchTol)
            {
                segStart++;
                continue;
            }

            int segEnd = segStart + 1;
            while (segEnd < stations.Count - 1)
            {
                double aMidNext = 0.5 * (stations[segEnd] + stations[segEnd + 1]);
                double gapNext = EvalPiecewiseLinear(highChain, aMidNext) - EvalPiecewiseLinear(lowChain, aMidNext);
                if (gapNext <= ExactPinchTol)
                {
                    break;
                }

                double gapAtNode = EvalPiecewiseLinear(highChain, stations[segEnd]) - EvalPiecewiseLinear(lowChain, stations[segEnd]);
                if (gapAtNode <= ExactPinchTol)
                {
                    break;
                }

                segEnd++;
            }

            double aLeft = stations[segStart];
            double aRight = stations[segEnd];
            var ringAb = new List<(double A, double B)>();
            var rolesAb = new List<byte>();

            double bLowLeft = EvalPiecewiseLinear(lowChain, aLeft);
            double bHighLeft = EvalPiecewiseLinear(highChain, aLeft);
            if (bHighLeft - bLowLeft > ExactPinchTol)
            {
                ringAb.Add((aLeft, bHighLeft));
                rolesAb.Add(2);
                ringAb.Add((aLeft, bLowLeft));
                rolesAb.Add(1);
            }
            else
            {
                ringAb.Add((aLeft, bLowLeft));
                rolesAb.Add(0);
            }

            for (int i = 0; i < lowChain.Count; i++)
            {
                if (lowChain[i].A > aLeft + 1e-13 && lowChain[i].A < aRight - 1e-13)
                {
                    ringAb.Add(lowChain[i]);
                    rolesAb.Add(1);
                }
            }

            double bLowRight = EvalPiecewiseLinear(lowChain, aRight);
            double bHighRight = EvalPiecewiseLinear(highChain, aRight);
            if (bHighRight - bLowRight > ExactPinchTol)
            {
                ringAb.Add((aRight, bLowRight));
                rolesAb.Add(1);
                ringAb.Add((aRight, bHighRight));
                rolesAb.Add(2);
            }
            else
            {
                ringAb.Add((aRight, bLowRight));
                rolesAb.Add(0);
            }

            for (int i = highChain.Count - 1; i >= 0; i--)
            {
                if (highChain[i].A > aLeft + 1e-13 && highChain[i].A < aRight - 1e-13)
                {
                    ringAb.Add(highChain[i]);
                    rolesAb.Add(2);
                }
            }

            var ringUv = new List<(double U, double V)>(ringAb.Count);
            byte[] rolesUv = rolesAb.ToArray();
            double minU = double.PositiveInfinity;
            double maxU = double.NegativeInfinity;
            double minV = double.PositiveInfinity;
            double maxV = double.NegativeInfinity;

            for (int i = 0; i < ringAb.Count; i++)
            {
                (double u, double v) = horizontalMode ? (ringAb[i].A, ringAb[i].B) : (ringAb[i].B, ringAb[i].A);
                ringUv.Add((u, v));
                if (u < minU) minU = u;
                if (u > maxU) maxU = u;
                if (v < minV) minV = v;
                if (v > maxV) maxV = v;
            }

            if (!horizontalMode)
            {
                ringUv.Reverse();
                Array.Reverse(rolesUv);
            }

            bool isAxisAlignedRect = IsAxisAlignedRectangle(ringUv, minU, maxU, minV, maxV);
            double obsResidualMm = MeasureStripObservedResidualMm(lowChain, highChain, aLeft, aRight, absHeight, sampleAb, ref stats.SampleEvaluations);

            TextureDemandKind kind = TextureDemandKind.Uncertified;
            double certBoundMm = double.NaN;

            stats.PyramidQueries++;
            index.Field.SampleRepeatRangeExact(minU, maxU, minV, maxV, out double sMinBox, out double sMaxBox, out _);
            double boxRangeMm = absHeight * Math.Max(0.0, sMaxBox - sMinBox);
            double unresolvedMm = Math.Max(1e-12, Math.Max(obsResidualMm, Math.Min(boxRangeMm, Math.Max(obsResidualMm, localAllow))));

            if (boxRangeMm <= localAllow)
            {
                kind = TextureDemandKind.Constant;
                certBoundMm = Math.Max(boxRangeMm, obsResidualMm);
                unresolvedMm = 0.0;
            }
            else
            {
                TextureField tex = index.Field;
                double epsU = 1e-11 * Math.Max(1.0, Math.Max(Math.Abs(minU), Math.Abs(maxU)) * tex.Width);
                double epsV = 1e-11 * Math.Max(1.0, Math.Max(Math.Abs(minV), Math.Abs(maxV)) * tex.Height);
                long haloIxLo = (long)Math.Floor((minU * tex.Width) - 0.5 - epsU) - 1L;
                long haloIxHi = (long)Math.Floor((maxU * tex.Width) - 0.5 + epsU) + 2L;
                long haloIyLo = (long)Math.Floor((minV * tex.Height) - 0.5 - epsV) - 1L;
                long haloIyHi = (long)Math.Floor((maxV * tex.Height) - 0.5 + epsV) + 2L;
                bool uniformU = index.IsUniformAlongU(haloIxLo, haloIxHi, haloIyLo, haloIyHi);
                bool uniformV = index.IsUniformAlongV(haloIxLo, haloIxHi, haloIyLo, haloIyHi);

                double certUMin = uniformU ? (Math.Floor((minU * tex.Width) - 0.5) + 0.75) / tex.Width : minU;
                double certUMax = uniformU ? certUMin + (1e-10 / tex.Width) : maxU;
                double certVMin = uniformV ? (Math.Floor((minV * tex.Height) - 0.5) + 0.75) / tex.Height : minV;
                double certVMax = uniformV ? certVMin + (1e-10 / tex.Height) : maxV;

                stats.AffineResidualChecks++;
                AffineHaloCertificate aff = TextureGeometryDemand.EvaluateAffineHaloCertificate(
                    index, certUMin, certUMax, certVMin, certVMax, signedHeight, localAllow);
                if (aff.HaloTexelsScanned > stats.MaxTexelsScanned) stats.MaxTexelsScanned = aff.HaloTexelsScanned;
                stats.TotalHaloTexelsScanned += aff.HaloTexelsScanned;
                if (aff.Certified)
                {
                    kind = TextureDemandKind.Affine;
                    certBoundMm = Math.Max(aff.BoundMm, obsResidualMm);
                    unresolvedMm = 0.0;
                }

                if (kind == TextureDemandKind.Uncertified &&
                    isAxisAlignedRect &&
                    (uniformU ^ uniformV) &&
                    DemandExact1DBound.TryComputeExact1DSegmentBoundMm(
                        tex,
                        variesAlongU: uniformV,
                        fixedCoord: uniformV ? minV : minU,
                        coordA: uniformV ? minU : minV,
                        coordB: uniformV ? maxU : maxV,
                        absHeight: absHeight,
                        out double exact1DBoundMm) &&
                    exact1DBoundMm <= localAllow &&
                    obsResidualMm <= exact1DBoundMm + 1e-12)
                {
                    kind = TextureDemandKind.LocalPolynomial;
                    certBoundMm = Math.Max(exact1DBoundMm, obsResidualMm);
                    unresolvedMm = 0.0;
                }

                if (kind == TextureDemandKind.Uncertified && DirectionalTensorGridBuilder.IsInsideSingleCatmullRomCell(tex, certUMin, certUMax, certVMin, certVMax))
                {
                    LocalPolynomialCertificate lp = TextureGeometryDemand.EvaluateLocalPolynomialCertificate(
                        tex, certUMin, certUMax, certVMin, certVMax, signedHeight, localAllow);
                    stats.SampleEvaluations += 20;
                    if (lp.Certified && obsResidualMm <= lp.BoundMm + 1e-12)
                    {
                        kind = TextureDemandKind.LocalPolynomial;
                        certBoundMm = Math.Max(lp.BoundMm, obsResidualMm);
                        unresolvedMm = 0.0;
                    }
                }
            }

            polygons.Add(new DirectionalTensorGrid.BlockPolygon(ringUv, rolesUv, kind, certBoundMm, obsResidualMm, unresolvedMm, isAxisAlignedRect));
            segStart = segEnd;
        }
    }

    internal static double EvalPiecewiseLinear(List<(double A, double B)> chain, double a)
    {
        if (a <= chain[0].A) return chain[0].B;
        if (a >= chain[^1].A) return chain[^1].B;
        int lo = 0;
        int hi = chain.Count - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) >> 1;
            if (chain[mid].A <= a) lo = mid;
            else hi = mid;
        }

        double denom = chain[hi].A - chain[lo].A;
        double t = denom > 0.0 ? (a - chain[lo].A) / denom : 0.0;
        return chain[lo].B + ((chain[hi].B - chain[lo].B) * t);
    }

    private static double MeasureStripObservedResidualMm(
        List<(double A, double B)> lowChain,
        List<(double A, double B)> highChain,
        double aLeft,
        double aRight,
        double absHeight,
        DirectionalStraightSeedRefiner.SampleAbDelegate sampleAb,
        ref int evalCount)
    {
        double maxErr = 0.0;
        const int probes = 4;
        for (int p = 1; p <= probes; p++)
        {
            double a = aLeft + (((aRight - aLeft) * p) / (probes + 1));
            double bL = EvalPiecewiseLinear(lowChain, a);
            double bH = EvalPiecewiseLinear(highChain, a);
            if (bH <= bL + 1e-13) continue;
            double zL = sampleAb(a, bL);
            double zH = sampleAb(a, bH);
            double zM = sampleAb(a, 0.5 * (bL + bH));
            evalCount += 3;
            double e = absHeight * Math.Abs(zM - (0.5 * (zL + zH)));
            if (e > maxErr) maxErr = e;
        }

        return maxErr;
    }

    private static bool IsAxisAlignedRectangle(
        List<(double U, double V)> ring,
        double minU,
        double maxU,
        double minV,
        double maxV)
    {
        const double eps = 1e-11;
        for (int i = 0; i < ring.Count; i++)
        {
            (double u, double v) = ring[i];
            bool onU = Math.Abs(u - minU) <= eps || Math.Abs(u - maxU) <= eps;
            bool onV = Math.Abs(v - minV) <= eps || Math.Abs(v - maxV) <= eps;
            if (!onU || !onV)
            {
                return false;
            }
        }

        return true;
    }
}
