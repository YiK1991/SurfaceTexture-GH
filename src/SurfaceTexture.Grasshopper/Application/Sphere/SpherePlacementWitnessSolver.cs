using System;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Inverts triplanar placement branches onto spherical triangles to find interior demand witnesses.</summary>
internal static class SpherePlacementWitnessSolver
{
    internal static bool TryBuildPlacementBranches(
        SpatialProjectionPlacement placement,
        CubeSpherePoint3 eX,
        CubeSpherePoint3 eY,
        CubeSpherePoint3 eZ,
        double cLocalX,
        double cLocalY,
        double cLocalZ,
        double radius,
        double cosRot,
        double sinRot,
        out SphereTriplanarDemandEvaluator.PlacementChannelBranch[] branches)
    {
        branches = new SphereTriplanarDemandEvaluator.PlacementChannelBranch[6];
        if (!eX.IsFinite || !eY.IsFinite || !eZ.IsFinite ||
            !double.IsFinite(cLocalX) || !double.IsFinite(cLocalY) || !double.IsFinite(cLocalZ) ||
            !double.IsFinite(cosRot) || !double.IsFinite(sinRot))
        {
            return false;
        }

        double invPu = 1.0 / placement.PeriodU;
        double invPv = 1.0 / placement.PeriodV;
        if (!double.IsFinite(invPu) || !double.IsFinite(invPv))
        {
            return false;
        }

        SphereTriplanarDemandEvaluator.PlacementChannelBranch MakeBranch(
            int axisIndex,
            int axisSign,
            int mirrorSign,
            CubeSpherePoint3 eA,
            double cA,
            CubeSpherePoint3 eB,
            double cB)
        {
            double s = mirrorSign;
            CubeSpherePoint3 aU = (((cosRot * s * radius) * invPu) * eA) + (((sinRot * radius) * invPu) * eB);
            double bU = (((cosRot * s * cA) + (sinRot * cB)) * invPu) + placement.OffsetU;
            CubeSpherePoint3 aV = (((-sinRot * s * radius) * invPv) * eA) + (((cosRot * radius) * invPv) * eB);
            double bV = (((-sinRot * s * cA) + (cosRot * cB)) * invPv) + placement.OffsetV;
            return new SphereTriplanarDemandEvaluator.PlacementChannelBranch(axisIndex, axisSign, mirrorSign, aU, bU, aV, bV);
        }

        branches[0] = MakeBranch(0,  1,  1, eY, cLocalY, eZ, cLocalZ);
        branches[1] = MakeBranch(0, -1, -1, eY, cLocalY, eZ, cLocalZ);
        branches[2] = MakeBranch(1,  1, -1, eX, cLocalX, eZ, cLocalZ);
        branches[3] = MakeBranch(1, -1,  1, eX, cLocalX, eZ, cLocalZ);
        branches[4] = MakeBranch(2,  1,  1, eX, cLocalX, eY, cLocalY);
        branches[5] = MakeBranch(2, -1, -1, eX, cLocalX, eY, cLocalY);

        for (int i = 0; i < 6; i++)
        {
            if (!branches[i].AUWorld.IsFinite || !branches[i].AVWorld.IsFinite ||
                !double.IsFinite(branches[i].BU) || !double.IsFinite(branches[i].BV))
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// Exact singularity-free inverse of one directed <see cref="SpatialProjection"/> branch in the
    /// orthonormal placement frame (Doc 54 §8.1). Reconstructs the local normal <c>m</c> on the unit
    /// sphere with the branch's exact sign and maps it back to world unit normal <c>mx*eX + my*eY + mz*eZ</c>.
    /// </summary>
    internal static bool TryInvertPlacementBranchOntoUnitSphere(
        SpatialProjectionPlacement placement,
        in SphereTriplanarDemandEvaluator.PlacementChannelBranch br,
        CubeSpherePoint3 eX,
        CubeSpherePoint3 eY,
        CubeSpherePoint3 eZ,
        double cLocalX,
        double cLocalY,
        double cLocalZ,
        double radius,
        double cosRot,
        double sinRot,
        double targetU,
        double targetV,
        out CubeSpherePoint3 worldUnitNormal)
    {
        worldUnitNormal = default;
        double rotA = (targetU - placement.OffsetU) * placement.PeriodU;
        double rotB = (targetV - placement.OffsetV) * placement.PeriodV;
        double a = (cosRot * rotA) - (sinRot * rotB);
        double b = (sinRot * rotA) + (cosRot * rotB);
        double invR = 1.0 / radius;

        double mA, mB;
        if (br.AxisIndex == 0) // YZ: a = mirrorSign * y, b = z
        {
            mA = ((br.MirrorSign * a) - cLocalY) * invR;
            mB = (b - cLocalZ) * invR;
        }
        else if (br.AxisIndex == 1) // XZ: a = mirrorSign * x, b = z
        {
            mA = ((br.MirrorSign * a) - cLocalX) * invR;
            mB = (b - cLocalZ) * invR;
        }
        else // XY: a = mirrorSign * x, b = y
        {
            mA = ((br.MirrorSign * a) - cLocalX) * invR;
            mB = (b - cLocalY) * invR;
        }

        double remSq = 1.0 - (mA * mA) - (mB * mB);
        if (remSq < -1e-9)
        {
            return false;
        }

        double mAxis = br.AxisSign * Math.Sqrt(Math.Max(0.0, remSq));
        double mx, my, mz;
        if (br.AxisIndex == 0) { mx = mAxis; my = mA; mz = mB; }
        else if (br.AxisIndex == 1) { mx = mA; my = mAxis; mz = mB; }
        else { mx = mA; my = mB; mz = mAxis; }

        CubeSpherePoint3 worldN = (mx * eX) + (my * eY) + (mz * eZ);
        double len = worldN.Length;
        if (!(len > 0.0) || !double.IsFinite(len))
        {
            return false;
        }

        worldUnitNormal = worldN * (1.0 / len);
        return worldUnitNormal.IsFinite;
    }

    /// <summary>
    /// Finds the point along the three edges of <c>T(n0, n1, n2)</c> that minimizes Euclidean distance
    /// in texel space <c>(u*w, v*h)</c> to an external texel center <c>(qU*w, qV*h)</c> (Doc 54 §8.2).
    /// Using texel-space distance rather than spherical angle preserves true bilinear hat-weight
    /// dominance under anisotropic <c>PeriodU != PeriodV</c>.
    /// </summary>
    internal static bool TryClosestUnitNormalOnTriangleTexelBoundary(
        CubeSpherePoint3 n0,
        CubeSpherePoint3 n1,
        CubeSpherePoint3 n2,
        double tx0, double ty0,
        double tx1, double ty1,
        double tx2, double ty2,
        double qx, double qy,
        out CubeSpherePoint3 boundaryUnitNormal)
    {
        boundaryUnitNormal = default;
        double bestDistSq = double.PositiveInfinity;
        CubeSpherePoint3 bestA = n0, bestB = n1;
        double bestT = 0.0;

        CheckEdge(n0, n1, tx0, ty0, tx1, ty1);
        CheckEdge(n1, n2, tx1, ty1, tx2, ty2);
        CheckEdge(n2, n0, tx2, ty2, tx0, ty0);

        CubeSpherePoint3 raw = (bestA * (1.0 - bestT)) + (bestB * bestT);
        double len = raw.Length;
        if (!(len > 0.0) || !double.IsFinite(len))
        {
            return false;
        }

        boundaryUnitNormal = raw * (1.0 / len);
        return boundaryUnitNormal.IsFinite;

        void CheckEdge(
            CubeSpherePoint3 na, CubeSpherePoint3 nb,
            double ax, double ay, double bx, double by)
        {
            double dx = bx - ax;
            double dy = by - ay;
            double segLenSq = (dx * dx) + (dy * dy);
            double t = segLenSq > 1e-18
                ? Math.Clamp((((qx - ax) * dx) + ((qy - ay) * dy)) / segLenSq, 0.0, 1.0)
                : 0.0;
            double px = ax + (t * dx);
            double py = ay + (t * dy);
            double ex = qx - px;
            double ey = qy - py;
            double dSq = (ex * ex) + (ey * ey);
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
                bestA = na;
                bestB = nb;
                bestT = t;
            }
        }
    }

    /// <summary>
    /// Scans a bounded (&lt;= 256) dilated texel window and returns unit-sphere witness normals for:
    /// (a) in-triangle minimum, maximum, and maximum linear-ramp deviation texels, AND
    /// (b) texel-space closest boundary witnesses whenever an external texel inside the dilated 2x2
    /// bilinear support window has a strictly lower or higher value than all in-triangle texels
    /// (fixing the <c>foundInTriangle</c> early-return gap of Doc 54 §8.2 @ 6ca88cb5).
    /// </summary>
    internal static bool TryFindInTriangleWitnessNormals(
        TextureField tex,
        SpatialProjectionPlacement placement,
        in SphereTriplanarDemandEvaluator.PlacementChannelBranch br,
        CubeSpherePoint3 eX,
        CubeSpherePoint3 eY,
        CubeSpherePoint3 eZ,
        double cLocalX,
        double cLocalY,
        double cLocalZ,
        double radius,
        double cosRot,
        double sinRot,
        CubeSphereFace face,
        CubeSpherePoint3 n0,
        CubeSpherePoint3 n1,
        CubeSpherePoint3 n2,
        (double U, double V) g0,
        (double U, double V) g1,
        (double U, double V) g2,
        double gDet,
        double dVert0,
        double dVert1,
        double dVert2,
        double height,
        double neutralBasis,
        double minU,
        double maxU,
        double minV,
        double maxV,
        out bool hasInteriorWitnesses,
        out CubeSpherePoint3 minCandN,
        out CubeSpherePoint3 maxCandN,
        out CubeSpherePoint3 maxDevCandN,
        out bool hasExtMinWitness,
        out CubeSpherePoint3 extMinBoundaryN,
        out bool hasExtMaxWitness,
        out CubeSpherePoint3 extMaxBoundaryN,
        out bool unresolvedBranch)
    {
        hasInteriorWitnesses = false;
        minCandN = default;
        maxCandN = default;
        maxDevCandN = default;
        hasExtMinWitness = false;
        extMinBoundaryN = default;
        hasExtMaxWitness = false;
        extMaxBoundaryN = default;
        unresolvedBranch = false;

        if (!double.IsFinite(minU) || !double.IsFinite(maxU) ||
            !double.IsFinite(minV) || !double.IsFinite(maxV))
        {
            unresolvedBranch = true;
            return false;
        }

        int w = tex.Width;
        int h = tex.Height;
        double lowX = Math.Floor((minU * w) - 0.5);
        double highX = Math.Floor((maxU * w) - 0.5) + 1.0;
        double lowY = Math.Floor((minV * h) - 0.5);
        double highY = Math.Floor((maxV * h) - 0.5) + 1.0;
        double spanX = highX - lowX + 1.0;
        double spanY = highY - lowY + 1.0;
        if (!double.IsFinite(spanX) || !double.IsFinite(spanY) ||
            !(spanX >= 1.0) || !(spanY >= 1.0) ||
            Math.Abs(lowX) > 9007199254740992.0 || Math.Abs(lowY) > 9007199254740992.0)
        {
            unresolvedBranch = true;
            return false;
        }

        if (spanX * spanY > SphereTriplanarDemandEvaluator.ExactWitnessTexelBudget)
        {
            unresolvedBranch = true;
            return false;
        }

        long firstX = (long)lowX;
        long firstY = (long)lowY;
        int countX = (int)spanX;
        int countY = (int)spanY;
        ReadOnlySpan<double> samples = tex.SamplesSpan;
        double invDet = 1.0 / gDet;

        double minVal = double.PositiveInfinity;
        double maxVal = double.NegativeInfinity;
        double maxDev = -1.0;

        double extMinVal = double.PositiveInfinity;
        double extMaxVal = double.NegativeInfinity;
        double extMinTx = 0.0, extMinTy = 0.0;
        double extMaxTx = 0.0, extMaxTy = 0.0;
        bool foundAnyWindowTexel = false;

        for (int yi = 0; yi < countY; yi++)
        {
            long gy = firstY + yi;
            int wy = WrapTexelIndex(gy, h) * w;
            double tyCenter = gy + 0.5;
            double vCenter = tyCenter / h;
            for (int xi = 0; xi < countX; xi++)
            {
                long gx = firstX + xi;
                int wx = WrapTexelIndex(gx, w);
                double val = samples[wy + wx];
                double txCenter = gx + 0.5;
                double uCenter = txCenter / w;

                if (!foundAnyWindowTexel)
                {
                    extMinVal = val; extMaxVal = val;
                    extMinTx = txCenter; extMinTy = tyCenter;
                    extMaxTx = txCenter; extMaxTy = tyCenter;
                    foundAnyWindowTexel = true;
                }
                else
                {
                    if (val < extMinVal) { extMinVal = val; extMinTx = txCenter; extMinTy = tyCenter; }
                    if (val > extMaxVal) { extMaxVal = val; extMaxTx = txCenter; extMaxTy = tyCenter; }
                }

                if (!TryInvertPlacementBranchOntoUnitSphere(
                        placement, in br, eX, eY, eZ, cLocalX, cLocalY, cLocalZ, radius, cosRot, sinRot,
                        uCenter, vCenter, out CubeSpherePoint3 candN) ||
                    !CubeSphereSphericalTriangle.IsUnitNormalInSphericalTriangle(n0, n1, n2, candN, tol: 1e-11) ||
                    !CubeSphereChart.TryProjectOntoFaceGnomonic(face, candN, out double cgU, out double cgV))
                {
                    continue;
                }

                double w1 = (((cgU - g0.U) * (g2.V - g0.V)) - ((g2.U - g0.U) * (cgV - g0.V))) * invDet;
                double w2 = (((g1.U - g0.U) * (cgV - g0.V)) - ((cgU - g0.U) * (g1.V - g0.V))) * invDet;
                double w0 = 1.0 - w1 - w2;
                double dInterp = (w0 * dVert0) + (w1 * dVert1) + (w2 * dVert2);
                double dTex = height * (val - neutralBasis);
                double dev = Math.Abs(dTex - dInterp);

                if (!hasInteriorWitnesses)
                {
                    minVal = val; maxVal = val; maxDev = dev;
                    minCandN = candN; maxCandN = candN; maxDevCandN = candN;
                    hasInteriorWitnesses = true;
                }
                else
                {
                    if (val < minVal) { minVal = val; minCandN = candN; }
                    if (val > maxVal) { maxVal = val; maxCandN = candN; }
                    if (dev > maxDev) { maxDev = dev; maxDevCandN = candN; }
                }
            }
        }

        // Check external bilinear-support extrema EVEN WHEN hasInteriorWitnesses is true (Doc 54 §8.2):
        // an ordinary texel center inside T must never suppress a strictly higher/lower external texel
        // whose 2x2 bilinear footprint overlaps T.
        if (foundAnyWindowTexel && (!hasInteriorWitnesses || extMinVal < minVal || extMaxVal > maxVal))
        {
            double tx0 = (CubeSpherePoint3.Dot(br.AUWorld, n0) + br.BU) * w;
            double ty0 = (CubeSpherePoint3.Dot(br.AVWorld, n0) + br.BV) * h;
            double tx1 = (CubeSpherePoint3.Dot(br.AUWorld, n1) + br.BU) * w;
            double ty1 = (CubeSpherePoint3.Dot(br.AVWorld, n1) + br.BV) * h;
            double tx2 = (CubeSpherePoint3.Dot(br.AUWorld, n2) + br.BU) * w;
            double ty2 = (CubeSpherePoint3.Dot(br.AVWorld, n2) + br.BV) * h;

            if ((!hasInteriorWitnesses || extMinVal < minVal) &&
                TryClosestUnitNormalOnTriangleTexelBoundary(
                    n0, n1, n2, tx0, ty0, tx1, ty1, tx2, ty2, extMinTx, extMinTy, out extMinBoundaryN))
            {
                hasExtMinWitness = true;
            }

            if ((!hasInteriorWitnesses || extMaxVal > maxVal) &&
                TryClosestUnitNormalOnTriangleTexelBoundary(
                    n0, n1, n2, tx0, ty0, tx1, ty1, tx2, ty2, extMaxTx, extMaxTy, out extMaxBoundaryN))
            {
                hasExtMaxWitness = true;
            }
        }

        if (hasInteriorWitnesses || hasExtMinWitness || hasExtMaxWitness)
        {
            return true;
        }

        unresolvedBranch = true;
        return false;
    }

    internal static int WrapTexelIndex(long index, int length)
    {
        long wrapped = index % length;
        return (int)(wrapped < 0 ? wrapped + length : wrapped);
    }

}
