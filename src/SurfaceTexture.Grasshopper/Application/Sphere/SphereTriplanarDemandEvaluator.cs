using System;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Triplanar triangle demand evaluation over active cube-sphere placement branches.</summary>
internal sealed class SphereTriplanarDemandEvaluator
{
    internal const double ActiveChannelWeightTol = 1e-12;
    internal const int ExactWitnessTexelBudget = 256;

    internal readonly record struct PlacementChannelBranch(
        int AxisIndex,
        int AxisSign,
        int MirrorSign,
        CubeSpherePoint3 AUWorld,
        double BU,
        CubeSpherePoint3 AVWorld,
        double BV);

    internal readonly record struct ActiveBranchBox(
        int BranchIdx,
        double MinU,
        double MaxU,
        double MinV,
        double MaxV,
        bool Exact);

    /// <summary>
    /// Qualifies a single-face closed untrimmed outward-oriented analytic sphere Brep without mutating it.
    /// Rejects inverted/reversed-orientation shells until inward-cavity support is explicitly qualified.
    /// </summary>

    private readonly CubeSpherePoint3 _coreCenter;
    private readonly double _sphereRadius;
    private readonly double _allowanceModelUnits;
    private readonly SpatialProjectionPlacement _placement;
    private readonly CubeSpherePoint3 _eX;
    private readonly CubeSpherePoint3 _eY;
    private readonly CubeSpherePoint3 _eZ;
    private readonly double _cLocalX;
    private readonly double _cLocalY;
    private readonly double _cLocalZ;
    private readonly double _cosRot;
    private readonly double _sinRot;
    private readonly Func<CubeSpherePoint3, CubeSpherePoint3, double> _evaluateDisplacement;
    private readonly TextureField _processedTex;
    private readonly double _neutralBasis;
    private readonly double _height;
    private readonly PlacementChannelBranch[] _branches;
    private readonly ActiveBranchBox[] _activeBoxes = new ActiveBranchBox[6];

    private SphereTriplanarDemandEvaluator(
        CubeSpherePoint3 coreCenter, double sphereRadius, double allowanceModelUnits,
        SpatialProjectionPlacement placement,
        CubeSpherePoint3 eX, CubeSpherePoint3 eY, CubeSpherePoint3 eZ,
        double cLocalX, double cLocalY, double cLocalZ, double cosRot, double sinRot,
        Func<CubeSpherePoint3, CubeSpherePoint3, double> evaluateDisplacement,
        TextureField processedTex, double neutralBasis, double height,
        PlacementChannelBranch[] branches)
    {
        _coreCenter = coreCenter; _sphereRadius = sphereRadius; _allowanceModelUnits = allowanceModelUnits;
        _placement = placement; _eX = eX; _eY = eY; _eZ = eZ;
        _cLocalX = cLocalX; _cLocalY = cLocalY; _cLocalZ = cLocalZ; _cosRot = cosRot; _sinRot = sinRot;
        _evaluateDisplacement = evaluateDisplacement; _processedTex = processedTex;
        _neutralBasis = neutralBasis; _height = height; _branches = branches;
    }

    internal static bool TryCreate(
        CubeSpherePoint3 coreCenter, double sphereRadius, double allowanceModelUnits,
        SpatialProjectionPlacement placement,
        Func<CubeSpherePoint3, CubeSpherePoint3, double> evaluateDisplacement,
        TextureField processedTex, TextureNeutral neutral, double height,
        out CubeSphereTriangleDemandEvaluator? demandEvaluator,
        out string? failureDetail)
    {
        demandEvaluator = null; failureDetail = null;
        if (height == 0.0) return true;
        var eX = new CubeSpherePoint3(placement.XAxisX, placement.XAxisY, placement.XAxisZ);
        var eY = new CubeSpherePoint3(placement.YAxisX, placement.YAxisY, placement.YAxisZ);
        var eZ = new CubeSpherePoint3(placement.ZAxisX, placement.ZAxisY, placement.ZAxisZ);
        var origin = new CubeSpherePoint3(placement.OriginX, placement.OriginY, placement.OriginZ);
        CubeSpherePoint3 centerDelta = coreCenter - origin;
        double cLocalX = CubeSpherePoint3.Dot(centerDelta, eX);
        double cLocalY = CubeSpherePoint3.Dot(centerDelta, eY);
        double cLocalZ = CubeSpherePoint3.Dot(centerDelta, eZ);
        double cosRot = Math.Cos(placement.RotationRadians);
        double sinRot = Math.Sin(placement.RotationRadians);
        if (!SpherePlacementWitnessSolver.TryBuildPlacementBranches(
                placement, eX, eY, eZ, cLocalX, cLocalY, cLocalZ,
                sphereRadius, cosRot, sinRot, out PlacementChannelBranch[] builtBranches))
        {
            failureDetail = "Sphere Triplanar placement frame or affine branch derivation failed (non-finite placement parameters).";
            return false;
        }
        double neutralBasis = neutral == TextureNeutral.Black ? 0.0 : 0.5;
        var instance = new SphereTriplanarDemandEvaluator(
            coreCenter, sphereRadius, allowanceModelUnits, placement, eX, eY, eZ,
            cLocalX, cLocalY, cLocalZ, cosRot, sinRot, evaluateDisplacement, processedTex, neutralBasis, height, builtBranches);
        demandEvaluator = instance.EvaluateTriplanarTriangleDemand;
        return true;
    }

        bool EvaluateTriplanarTriangleDemand(
            CubeSphereFace face,
            (double U, double V) g0,
            (double U, double V) g1,
            (double U, double V) g2,
            CubeSpherePoint3 v0,
            CubeSpherePoint3 v1,
            CubeSpherePoint3 v2,
            double observedMinD,
            double observedMaxD,
            double sampledVectorError,
            out double measuredWitnessError,
            out double refinementHintError)
        {
            measuredWitnessError = sampledVectorError;
            refinementHintError = 0.0;

            if (!CubeSphereChart.TryEvaluateGnomonicPositionNormal(face, g0.U, g0.V, _coreCenter, _sphereRadius, out _, out CubeSpherePoint3 n0) ||
                !CubeSphereChart.TryEvaluateGnomonicPositionNormal(face, g1.U, g1.V, _coreCenter, _sphereRadius, out _, out CubeSpherePoint3 n1) ||
                !CubeSphereChart.TryEvaluateGnomonicPositionNormal(face, g2.U, g2.V, _coreCenter, _sphereRadius, out _, out CubeSpherePoint3 n2))
            {
                return false;
            }

            // 1. Exact continuous placement-local normal component bounds m = (n·_eX, n·_eY, n·_eZ)
            // over the spherical triangle (Doc 54 §8.1: honors tilted and 90°-swapped Placement Planes).
            if (!CubeSphereSphericalTriangle.TryComputeLinearFunctionExtremaOnSphericalTriangle(n0, n1, n2, _eX, 0.0, out double minMx, out double maxMx) ||
                !CubeSphereSphericalTriangle.TryComputeLinearFunctionExtremaOnSphericalTriangle(n0, n1, n2, _eY, 0.0, out double minMy, out double maxMy) ||
                !CubeSphereSphericalTriangle.TryComputeLinearFunctionExtremaOnSphericalTriangle(n0, n1, n2, _eZ, 0.0, out double minMz, out double maxMz))
            {
                return false;
            }

            // Exact continuous per-channel fourth-power Triplanar weight intervals [wMin, wMax]
            // matching SpatialProjection.TryProject (p = 4).
            double loAbsX = minMx <= 0.0 && maxMx >= 0.0 ? 0.0 : Math.Min(Math.Abs(minMx), Math.Abs(maxMx));
            double hiAbsX = Math.Max(Math.Abs(minMx), Math.Abs(maxMx));
            double loAbsY = minMy <= 0.0 && maxMy >= 0.0 ? 0.0 : Math.Min(Math.Abs(minMy), Math.Abs(maxMy));
            double hiAbsY = Math.Max(Math.Abs(minMy), Math.Abs(maxMy));
            double loAbsZ = minMz <= 0.0 && maxMz >= 0.0 ? 0.0 : Math.Min(Math.Abs(minMz), Math.Abs(maxMz));
            double hiAbsZ = Math.Max(Math.Abs(minMz), Math.Abs(maxMz));

            double loXp = Pow4(loAbsX), hiXp = Pow4(hiAbsX);
            double loYp = Pow4(loAbsY), hiYp = Pow4(hiAbsY);
            double loZp = Pow4(loAbsZ), hiZp = Pow4(hiAbsZ);

            double wMinYz = loXp > 0.0 ? loXp / (loXp + hiYp + hiZp) : 0.0;
            double wMaxYz = hiXp > 0.0 ? hiXp / Math.Max(1e-30, hiXp + loYp + loZp) : 0.0;
            double wMinXz = loYp > 0.0 ? loYp / (hiXp + loYp + hiZp) : 0.0;
            double wMaxXz = hiYp > 0.0 ? hiYp / Math.Max(1e-30, loXp + hiYp + loZp) : 0.0;
            double wMinXy = loZp > 0.0 ? loZp / (hiXp + hiYp + loZp) : 0.0;
            double wMaxXy = hiZp > 0.0 ? hiZp / Math.Max(1e-30, loXp + loYp + hiZp) : 0.0;

            // 2. Exact continuous UV envelopes per active channel & local-normal sign branch.
            // Any extrema failure fails closed (Doc 54 §8.2: never silently drop active branch demand).
            double cMinYz = double.PositiveInfinity, cMaxYz = double.NegativeInfinity;
            double cMinXz = double.PositiveInfinity, cMaxXz = double.NegativeInfinity;
            double cMinXy = double.PositiveInfinity, cMaxXy = double.NegativeInfinity;
            bool anyUnresolvedBranch = false;
            int activeBoxCount = 0;

            bool TryEvaluateBranch(int bIdx, bool branchActive, ref double chMin, ref double chMax)
            {
                if (!branchActive) return true;
                PlacementChannelBranch br = _branches![bIdx];
                if (!CubeSphereSphericalTriangle.TryComputeLinearFunctionExtremaOnSphericalTriangle(n0, n1, n2, br.AUWorld, br.BU, out double minU, out double maxU) ||
                    !CubeSphereSphericalTriangle.TryComputeLinearFunctionExtremaOnSphericalTriangle(n0, n1, n2, br.AVWorld, br.BV, out double minV, out double maxV))
                {
                    return false;
                }

                _processedTex.SampleRepeatRangeExact(minU, maxU, minV, maxV, out double bMin, out double bMax, out bool exact);
                if (bMin < chMin) chMin = bMin;
                if (bMax > chMax) chMax = bMax;
                if (!exact) anyUnresolvedBranch = true;
                _activeBoxes[activeBoxCount++] = new ActiveBranchBox(bIdx, minU, maxU, minV, maxV, exact);
                return true;
            }

            if (wMaxYz > ActiveChannelWeightTol)
            {
                if (!TryEvaluateBranch(0, maxMx >= 0.0, ref cMinYz, ref cMaxYz) ||
                    !TryEvaluateBranch(1, minMx < 0.0, ref cMinYz, ref cMaxYz))
                {
                    return false;
                }
            }

            if (wMaxXz > ActiveChannelWeightTol)
            {
                if (!TryEvaluateBranch(2, maxMy >= 0.0, ref cMinXz, ref cMaxXz) ||
                    !TryEvaluateBranch(3, minMy < 0.0, ref cMinXz, ref cMaxXz))
                {
                    return false;
                }
            }

            if (wMaxXy > ActiveChannelWeightTol)
            {
                if (!TryEvaluateBranch(4, maxMz >= 0.0, ref cMinXy, ref cMaxXy) ||
                    !TryEvaluateBranch(5, minMz < 0.0, ref cMinXy, ref cMaxXy))
                {
                    return false;
                }
            }

            if (activeBoxCount == 0)
            {
                return false;
            }

            // 3. Exact weighted Triplanar blend interval.
            double lowestActiveMin = double.PositiveInfinity;
            double highestActiveMax = double.NegativeInfinity;
            double fixedMinSum = 0.0;
            double fixedMaxSum = 0.0;
            double fixedWeightSum = 0.0;

            void AccumulateWeighted(double wMin, double wMax, double cMin, double cMax)
            {
                if (!(wMax > ActiveChannelWeightTol) || !double.IsFinite(cMin) || !double.IsFinite(cMax))
                {
                    return;
                }

                fixedMinSum += wMin * cMin;
                fixedMaxSum += wMin * cMax;
                fixedWeightSum += wMin;
                if (cMin < lowestActiveMin) lowestActiveMin = cMin;
                if (cMax > highestActiveMax) highestActiveMax = cMax;
            }

            AccumulateWeighted(wMinYz, wMaxYz, cMinYz, cMaxYz);
            AccumulateWeighted(wMinXz, wMaxXz, cMinXz, cMaxXz);
            AccumulateWeighted(wMinXy, wMaxXy, cMinXy, cMaxXy);

            if (!double.IsFinite(lowestActiveMin) || !double.IsFinite(highestActiveMax))
            {
                return false;
            }

            double remWeight = Math.Max(0.0, 1.0 - fixedWeightSum);
            double blendMinS = fixedMinSum + (remWeight * lowestActiveMin);
            double blendMaxS = fixedMaxSum + (remWeight * highestActiveMax);

            double dLo = _height * (blendMinS - _neutralBasis);
            double dHi = _height * (blendMaxS - _neutralBasis);
            double blendMinD = Math.Min(dLo, dHi);
            double blendMaxD = Math.Max(dLo, dHi);

            // Sampled-only fast-path exit: when the full weighted displacement span is within allowance
            // and the 7-point curvature+displacement stencil already passed, skip witness scanning.
            if (blendMaxD - blendMinD <= _allowanceModelUnits)
            {
                return true;
            }

            // 4. Exact <=256-texel witness scan in _placement-local coordinates:
            // tracks in-triangle min, max, and maximum linear-ramp deviation |dTex - dInterp|, AND
            // independently checks dilated 2x2 bilinear-support extreme texels whose centers lie outside
            // T(n0,n1,n2) even when T already contains ordinary interior texels (Doc 54 §8.2 @ 6ca88cb5).
            // External extreme texels are projected onto T's boundary in texel-UV space (u*w, v*h) so
            // anisotropic PeriodU/V maximizes true bilinear hat contribution rather than spherical angle.
            double bestMeasured = sampledVectorError;
            double gDet = ((g1.U - g0.U) * (g2.V - g0.V)) - ((g2.U - g0.U) * (g1.V - g0.V));
            bool hasValidGnomonicArea = Math.Abs(gDet) > 1e-18;
            double dVert0 = v0.DistanceTo(_coreCenter) - _sphereRadius;
            double dVert1 = v1.DistanceTo(_coreCenter) - _sphereRadius;
            double dVert2 = v2.DistanceTo(_coreCenter) - _sphereRadius;

            if (hasValidGnomonicArea)
            {
                for (int i = 0; i < activeBoxCount; i++)
                {
                    ActiveBranchBox box = _activeBoxes[i];
                    if (!box.Exact)
                    {
                        continue;
                    }

                    PlacementChannelBranch br = _branches![box.BranchIdx];
                    if (!SpherePlacementWitnessSolver.TryFindInTriangleWitnessNormals(
                            _processedTex, _placement, in br,
                            _eX, _eY, _eZ, _cLocalX, _cLocalY, _cLocalZ, _sphereRadius, _cosRot, _sinRot,
                            face, n0, n1, n2, g0, g1, g2, gDet,
                            dVert0, dVert1, dVert2, _height, _neutralBasis,
                            box.MinU, box.MaxU, box.MinV, box.MaxV,
                            out bool hasInteriorWitnesses,
                            out CubeSpherePoint3 minCandN,
                            out CubeSpherePoint3 maxCandN,
                            out CubeSpherePoint3 maxDevCandN,
                            out bool hasExtMinWitness,
                            out CubeSpherePoint3 extMinBoundaryN,
                            out bool hasExtMaxWitness,
                            out CubeSpherePoint3 extMaxBoundaryN,
                            out bool unresolvedBranch))
                    {
                        if (unresolvedBranch)
                        {
                            anyUnresolvedBranch = true;
                        }

                        continue;
                    }

                    if (hasInteriorWitnesses)
                    {
                        if (!TryEvaluateWitnessAtUnitNormal(minCandN, face, g0, g1, g2, gDet, v0, v1, v2, ref bestMeasured) ||
                            !TryEvaluateWitnessAtUnitNormal(maxCandN, face, g0, g1, g2, gDet, v0, v1, v2, ref bestMeasured) ||
                            !TryEvaluateWitnessAtUnitNormal(maxDevCandN, face, g0, g1, g2, gDet, v0, v1, v2, ref bestMeasured))
                        {
                            return false;
                        }
                    }

                    if (hasExtMinWitness &&
                        !TryEvaluateWitnessAtUnitNormal(extMinBoundaryN, face, g0, g1, g2, gDet, v0, v1, v2, ref bestMeasured))
                    {
                        return false;
                    }

                    if (hasExtMaxWitness &&
                        !TryEvaluateWitnessAtUnitNormal(extMaxBoundaryN, face, g0, g1, g2, gDet, v0, v1, v2, ref bestMeasured))
                    {
                        return false;
                    }
                }
            }
            else
            {
                anyUnresolvedBranch = true;
            }

            measuredWitnessError = bestMeasured;
            if (measuredWitnessError > _allowanceModelUnits)
            {
                return true;
            }

            // 5. Whenever a coarse (>256 texel) or unresolved branch still hides unobserved range,
            // emit a separate scheduling hint (never into MaxMeasuredVectorError) so LEPP subdivides
            // down to the exact witness regime.
            if (anyUnresolvedBranch)
            {
                double hiddenExcursion = Math.Max(0.0, Math.Max(blendMaxD - observedMaxD, observedMinD - blendMinD));
                if (hiddenExcursion > _allowanceModelUnits)
                {
                    refinementHintError = hiddenExcursion;
                }
                else
                {
                    double span = blendMaxD - blendMinD;
                    if (span > 2.0 * _allowanceModelUnits)
                    {
                        refinementHintError = 0.5 * span;
                    }
                }
            }

            return true;
        }

        bool TryEvaluateWitnessAtUnitNormal(
            CubeSpherePoint3 candN,
            CubeSphereFace face,
            (double U, double V) g0,
            (double U, double V) g1,
            (double U, double V) g2,
            double gDet,
            CubeSpherePoint3 v0,
            CubeSpherePoint3 v1,
            CubeSpherePoint3 v2,
            ref double bestMeasured)
        {
            if (!CubeSphereChart.TryProjectOntoFaceGnomonic(face, candN, out double cgU, out double cgV))
            {
                return true;
            }

            double invDet = 1.0 / gDet;
            double w1 = (((cgU - g0.U) * (g2.V - g0.V)) - ((g2.U - g0.U) * (cgV - g0.V))) * invDet;
            double w2 = (((g1.U - g0.U) * (cgV - g0.V)) - ((cgU - g0.U) * (g1.V - g0.V))) * invDet;
            double w0 = 1.0 - w1 - w2;
            if (w0 < -1e-9 || w1 < -1e-9 || w2 < -1e-9)
            {
                return true;
            }

            w0 = Math.Clamp(w0, 0.0, 1.0);
            w1 = Math.Clamp(w1, 0.0, 1.0);
            w2 = Math.Clamp(w2, 0.0, 1.0);
            double wSum = w0 + w1 + w2;
            if (!(wSum > 0.0)) return true;
            w0 /= wSum; w1 /= wSum; w2 /= wSum;

            CubeSpherePoint3 pos = _coreCenter + (_sphereRadius * candN);
            double d = _evaluateDisplacement(pos, candN);
            double displacedRadius = _sphereRadius + d;
            if (!double.IsFinite(d) || !double.IsFinite(displacedRadius) || !(displacedRadius > 0.0))
            {
                return false;
            }

            CubeSpherePoint3 targetPhi = pos + (candN * d);
            double err = CubeSphereSphericalTriangle.ComputeTriangleVectorError(targetPhi, v0, v1, v2, w0, w1, w2);
            if (!double.IsFinite(err))
            {
                return false;
            }

            if (err > bestMeasured)
            {
                bestMeasured = err;
            }

            return true;
        }

    internal static double Pow4(double value)
    {
        double sq = value * value;
        return sq * sq;
    }
}
