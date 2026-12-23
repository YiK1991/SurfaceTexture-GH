using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Tensor-grid, derivative-profile and canonical motif models for directional meshing.</summary>
internal static class DirectionalTensorGrid
{
    internal const double CoordClusterTolerance = 1e-11;
    internal const double PinchEpsFraction = 1e-6;

    internal readonly record struct BlockDerivativeProfile(
        double MaxAbsKPerp,
        double MaxGradNorm,
        double MaxSliceTangentSinDeviation);

    internal readonly struct TensorSample
    {
        internal TensorSample(double sxx, double sxy, double syy, double coherence, double nx, double ny, double kPerp, double kPara)
        {
            Sxx = sxx;
            Sxy = sxy;
            Syy = syy;
            Coherence = coherence;
            Nx = nx;
            Ny = ny;
            KPerp = kPerp;
            KPara = kPara;
        }

        internal double Sxx { get; }
        internal double Sxy { get; }
        internal double Syy { get; }
        internal double Coherence { get; }
        internal double Nx { get; }
        internal double Ny { get; }
        internal double KPerp { get; }
        internal double KPara { get; }
    }

    internal sealed class TensorGrid
    {
        private readonly long _kx0;
        private readonly long _ky0;
        private readonly int _gridW;
        private readonly int _gridH;
        private readonly int _fieldW;
        private readonly int _fieldH;
        private readonly bool _periodicWrap;
        internal readonly TensorSample[] _cells;

        internal TensorGrid(
            long kx0,
            long ky0,
            int gridW,
            int gridH,
            int fieldW,
            int fieldH,
            bool periodicWrap,
            double periodU,
            double periodV,
            TensorSample[] cells)
        {
            _kx0 = kx0;
            _ky0 = ky0;
            _gridW = gridW;
            _gridH = gridH;
            _fieldW = fieldW;
            _fieldH = fieldH;
            _periodicWrap = periodicWrap;
            PeriodU = periodU;
            PeriodV = periodV;
            _cells = cells;
        }

        internal double PeriodU { get; }
        internal double PeriodV { get; }

        internal BlockDerivativeProfile AnalyzeBlockAlongAxis(
            double uMin,
            double uMax,
            double vMin,
            double vMax,
            bool horizontalMode,
            double physTx,
            double physTy,
            Span<double> sliceDomTx,
            Span<double> sliceDomTy,
            Span<double> sliceSumEnergy)
        {
            sliceDomTx.Clear();
            sliceDomTy.Clear();
            sliceSumEnergy.Clear();

            long x0 = (long)Math.Floor(uMin * _fieldW);
            long x1 = Math.Max(x0, (long)Math.Ceiling(uMax * _fieldW) - 1L);
            long y0 = (long)Math.Floor(vMin * _fieldH);
            long y1 = Math.Max(y0, (long)Math.Ceiling(vMax * _fieldH) - 1L);

            if (!_periodicWrap)
            {
                x0 = Math.Clamp(x0, _kx0, _kx0 + _gridW - 1L);
                x1 = Math.Clamp(x1, x0, _kx0 + _gridW - 1L);
                y0 = Math.Clamp(y0, _ky0, _ky0 + _gridH - 1L);
                y1 = Math.Clamp(y1, y0, _ky0 + _gridH - 1L);
            }
            else
            {
                if (x1 - x0 + 1L > _gridW)
                {
                    x0 = 0L;
                    x1 = _gridW - 1L;
                }

                if (y1 - y0 + 1L > _gridH)
                {
                    y0 = 0L;
                    y1 = _gridH - 1L;
                }
            }

            double maxKPerp = 0.0;
            double maxGradNorm = 0.0;
            double sumTr = 0.0;
            int count = 0;

            int sliceCount = sliceDomTx.Length;
            long aMinIdx = horizontalMode ? x0 : y0;
            long aSpanIdx = Math.Max(1L, (horizontalMode ? (x1 - x0) : (y1 - y0)) + 1L);

            for (long iy = y0; iy <= y1; iy++)
            {
                int cy = _periodicWrap ? DirectionalPolygonMesher.WrapIndex(iy, _gridH) : (int)(iy - _ky0);
                int row = cy * _gridW;
                for (long ix = x0; ix <= x1; ix++)
                {
                    int cx = _periodicWrap ? DirectionalPolygonMesher.WrapIndex(ix, _gridW) : (int)(ix - _kx0);
                    TensorSample s = _cells[row + cx];

                    double absKn = Math.Abs(s.KPerp);
                    if (absKn > maxKPerp) maxKPerp = absKn;

                    double tr = s.Sxx + s.Syy;
                    sumTr += tr;
                    double gradNorm = tr > 0.0 ? Math.Sqrt(tr) : 0.0;
                    if (gradNorm > maxGradNorm) maxGradNorm = gradNorm;
                    count++;

                    if (sliceCount > 0)
                    {
                        long aLocal = (horizontalMode ? ix : iy) - aMinIdx;
                        int slice = (int)Math.Clamp((aLocal * sliceCount) / aSpanIdx, 0L, sliceCount - 1L);

                        if (tr > 1e-18)
                        {
                            double tx = -s.Ny;
                            double ty = s.Nx;
                            if ((tx * physTx) + (ty * physTy) < 0.0)
                            {
                                tx = -tx;
                                ty = -ty;
                            }

                            sliceDomTx[slice] += tr * tx;
                            sliceDomTy[slice] += tr * ty;
                            sliceSumEnergy[slice] += tr;
                        }
                    }
                }
            }

            double activeEnergyThreshold = count > 0 ? 0.02 * (sumTr / count) : 1e-18;
            double maxSliceSinDev = 0.0;
            for (int s = 0; s < sliceCount; s++)
            {
                double tx = sliceDomTx[s];
                double ty = sliceDomTy[s];
                double len = Math.Sqrt((tx * tx) + (ty * ty));
                if (len > 1e-18)
                {
                    sliceDomTx[s] = tx / len;
                    sliceDomTy[s] = ty / len;
                    if (sliceSumEnergy[s] > activeEnergyThreshold)
                    {
                        double sliceCross = Math.Abs((sliceDomTx[s] * physTy) - (sliceDomTy[s] * physTx));
                        if (sliceCross > maxSliceSinDev) maxSliceSinDev = sliceCross;
                    }
                }
                else
                {
                    sliceDomTx[s] = physTx;
                    sliceDomTy[s] = physTy;
                }
            }

            return new BlockDerivativeProfile(maxKPerp, maxGradNorm, maxSliceSinDev);
        }

        internal void SummarizeBlock(
            double uMin,
            double uMax,
            double vMin,
            double vMax,
            out double blockCoherence,
            out double meanLocalCoherence,
            out double lowCoherenceEnergyFraction,
            out double nx,
            out double ny,
            out double meanAnisotropy)
        {
            long x0 = (long)Math.Floor(uMin * _fieldW);
            long x1 = Math.Max(x0, (long)Math.Ceiling(uMax * _fieldW) - 1L);
            long y0 = (long)Math.Floor(vMin * _fieldH);
            long y1 = Math.Max(y0, (long)Math.Ceiling(vMax * _fieldH) - 1L);

            if (!_periodicWrap)
            {
                x0 = Math.Clamp(x0, _kx0, _kx0 + _gridW - 1L);
                x1 = Math.Clamp(x1, x0, _kx0 + _gridW - 1L);
                y0 = Math.Clamp(y0, _ky0, _ky0 + _gridH - 1L);
                y1 = Math.Clamp(y1, y0, _ky0 + _gridH - 1L);
            }
            else
            {
                if (x1 - x0 + 1L > _gridW)
                {
                    x0 = 0L;
                    x1 = _gridW - 1L;
                }

                if (y1 - y0 + 1L > _gridH)
                {
                    y0 = 0L;
                    y1 = _gridH - 1L;
                }
            }

            double sumSxx = 0.0;
            double sumSxy = 0.0;
            double sumSyy = 0.0;
            double sumCoh = 0.0;
            double sumLowCohEnergy = 0.0;
            double sumKPerp = 0.0;
            double sumKPara = 0.0;
            int count = 0;

            for (long iy = y0; iy <= y1; iy++)
            {
                int cy = _periodicWrap ? DirectionalPolygonMesher.WrapIndex(iy, _gridH) : (int)(iy - _ky0);
                int row = cy * _gridW;
                for (long ix = x0; ix <= x1; ix++)
                {
                    int cx = _periodicWrap ? DirectionalPolygonMesher.WrapIndex(ix, _gridW) : (int)(ix - _kx0);
                    TensorSample s = _cells[row + cx];
                    sumSxx += s.Sxx;
                    sumSxy += s.Sxy;
                    sumSyy += s.Syy;
                    sumCoh += s.Coherence;
                    if (s.Coherence < 0.22)
                    {
                        sumLowCohEnergy += s.Sxx + s.Syy;
                    }

                    sumKPerp += Math.Abs(s.KPerp);
                    sumKPara += Math.Abs(s.KPara);
                    count++;
                }
            }

            if (count == 0)
            {
                blockCoherence = 0.0;
                meanLocalCoherence = 0.0;
                lowCoherenceEnergyFraction = 0.0;
                nx = 1.0;
                ny = 0.0;
                meanAnisotropy = 1.0;
                return;
            }

            meanLocalCoherence = sumCoh / count;
            DirectionalTensorGridBuilder.DecomposeSymmetricTensor(sumSxx, sumSxy, sumSyy, out double l1, out double l2, out nx, out ny);
            double tr = l1 + l2;
            lowCoherenceEnergyFraction = tr > 1e-18 ? sumLowCohEnergy / tr : 0.0;
            blockCoherence = tr > 1e-18 ? Math.Pow((l1 - l2) / tr, 2.0) : 0.0;
            meanAnisotropy = sumKPara > 1e-12 ? Math.Max(1.0, sumKPerp / sumKPara) : (blockCoherence > 0.5 ? 10.0 : 1.0);
        }
    }

    internal sealed class BlockPolygon
    {
        internal BlockPolygon(
            List<(double U, double V)> ring,
            byte[]? ringRoles,
            TextureDemandKind kind,
            double certifiedBoundMm,
            double observedResidualMm,
            double unresolvedDemandMm,
            bool isAxisAligned)
        {
            Ring = ring;
            RingRoles = ringRoles;
            Kind = kind;
            CertifiedBoundMm = certifiedBoundMm;
            ObservedResidualMm = observedResidualMm;
            UnresolvedDemandMm = unresolvedDemandMm;
            IsAxisAligned = isAxisAligned;
        }

        internal List<(double U, double V)> Ring { get; }
        internal byte[]? RingRoles { get; }
        internal TextureDemandKind Kind { get; }
        internal double CertifiedBoundMm { get; }
        internal double ObservedResidualMm { get; }
        internal double UnresolvedDemandMm { get; }
        internal bool IsAxisAligned { get; }
    }

    internal struct DirectionalBuildStats
    {
        internal int DirectionalBlockCount;
        internal int IsotropicFallbackBlockCount;
        internal int ContourPolylineCount;
        internal int SampleEvaluations;
        internal int PyramidQueries;
        internal int AffineResidualChecks;
        internal int MaxTexelsScanned;
        internal int TotalHaloTexelsScanned;
        internal int ResidualRefinementOps;
        internal TinStopReason TinStop;
    }

    internal sealed class CanonicalDirectionalMotifPayload
    {
        internal CanonicalDirectionalMotifPayload(
            List<TextureDemandRegion> regions,
            List<DemandMeshVertex> vertices,
            List<DemandMeshTriangle> triangles,
            DirectionalBuildStats buildStats,
            double totalAnalysisMs,
            double buildMs,
            double blockCoh,
            double meanCoh,
            double nx,
            double ny,
            double aniso)
        {
            Regions = regions;
            Vertices = vertices;
            Triangles = triangles;
            BuildStats = buildStats;
            TotalAnalysisMs = totalAnalysisMs;
            BuildMs = buildMs;
            BlockCoh = blockCoh;
            MeanCoh = meanCoh;
            Nx = nx;
            Ny = ny;
            Aniso = aniso;
        }

        internal List<TextureDemandRegion> Regions { get; }
        internal List<DemandMeshVertex> Vertices { get; }
        internal List<DemandMeshTriangle> Triangles { get; }
        internal DirectionalBuildStats BuildStats { get; }
        internal double TotalAnalysisMs { get; }
        internal double BuildMs { get; }
        internal double BlockCoh { get; }
        internal double MeanCoh { get; }
        internal double Nx { get; }
        internal double Ny { get; }
        internal double Aniso { get; }
    }
}
