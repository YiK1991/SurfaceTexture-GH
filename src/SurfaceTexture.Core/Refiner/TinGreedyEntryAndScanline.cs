using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Greedy TIN entrypoints, local allowance queries and sub-cell scanline planning.</summary>
internal static class TinGreedyEntryAndScanline
{
    internal static void BuildGreedyDataDependentTinMesh(
        DemandFieldIndex index,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double? relativeFeatureAllowanceFraction,
        double minSubTexelSpan,
        int maxOutputTriangles,
        double domUMin,
        double domUMax,
        double domVMin,
        double domVMax,
        bool periodicBoundaries,
        int initialCols,
        int initialRows,
        int maxResidualRefinementOps,
        out List<TextureDemandRegion> regions,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles,
        out int sampleEvaluations,
        out int dataDependentFlips,
        out int residualRefinementOps,
        out TinStopReason stopReason,
        bool directUvSampling = true,
        bool stage2BernsteinPolish = false) =>
        TinGreedyEntryAndScanline.BuildGreedyDataDependentTinMesh(
            index,
            placement,
            neutral,
            height,
            errorAllowanceMm,
            relativeFeatureAllowanceFraction,
            minSubTexelSpan,
            maxOutputTriangles,
            domUMin,
            domUMax,
            domVMin,
            domVMax,
            periodicBoundaries,
            initialCols,
            initialRows,
            maxResidualRefinementOps,
            out regions,
            out vertices,
            out triangles,
            out sampleEvaluations,
            out dataDependentFlips,
            out residualRefinementOps,
            out stopReason,
            out _,
            directUvSampling,
            stage2BernsteinPolish,
            enableNarrowAFastPath: true);

    internal static void BuildGreedyDataDependentTinMesh(
        DemandFieldIndex index,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double errorAllowanceMm,
        double? relativeFeatureAllowanceFraction,
        double minSubTexelSpan,
        int maxOutputTriangles,
        double domUMin,
        double domUMax,
        double domVMin,
        double domVMax,
        bool periodicBoundaries,
        int initialCols,
        int initialRows,
        int maxResidualRefinementOps,
        out List<TextureDemandRegion> regions,
        out List<DemandMeshVertex> vertices,
        out List<DemandMeshTriangle> triangles,
        out int sampleEvaluations,
        out int dataDependentFlips,
        out int residualRefinementOps,
        out TinStopReason stopReason,
        out DataDependentTinMesh.Stage2PolishStats stage2Stats,
        bool directUvSampling = true,
        bool stage2BernsteinPolish = false,
        bool enableNarrowAFastPath = true)
    {
        double xDomMin = (domUMin * index.Width) - 0.5;
        double xDomMax = (domUMax * index.Width) - 0.5;
        double yDomMin = (domVMin * index.Height) - 0.5;
        double yDomMax = (domVMax * index.Height) - 0.5;

        var triMesh = new DataDependentTinMesh(
            index.Field,
            placement,
            neutral,
            height,
            xDomMin,
            xDomMax,
            yDomMin,
            yDomMax,
            domUMin,
            domUMax,
            domVMin,
            domVMax,
            periodicBoundaries,
            directUvSampling: directUvSampling);

        triMesh._tinField.ConfigureLocalAllowanceLookup(index, Math.Abs(height), errorAllowanceMm, relativeFeatureAllowanceFraction);
        sampleEvaluations = 0;
        residualRefinementOps = 0;
        TinPslgAndGreedyRefiner.InitializeDomainGrid(triMesh, initialCols, initialRows, ref sampleEvaluations);
        int remainingOps = Math.Max(0, maxResidualRefinementOps);
        if (initialCols == 1 && initialRows == 1 && remainingOps > 0)
        {
            int seeded = TinPslgAndGreedyRefiner.SeedSparseDemandSites(triMesh, errorAllowanceMm, maxOutputTriangles, remainingOps, ref sampleEvaluations);
            residualRefinementOps += seeded;
            remainingOps -= seeded;
        }
        TinGreedyRefinementLoop.RefineGreedyDataDependentTin(triMesh, 
            index,
            errorAllowanceMm,
            minSubTexelSpan,
            maxOutputTriangles,
            ref sampleEvaluations,
            out dataDependentFlips,
            out int refineOps,
            remainingOps,
            out stopReason,
            stage2BernsteinPolish: stage2BernsteinPolish,
            enableNarrowAFastPath: enableNarrowAFastPath);
        stage2Stats = triMesh._lastStage2Stats;
        residualRefinementOps += refineOps;
        TinMeshExportAndLocate.ExportMesh(triMesh, out regions, out vertices, out triangles);
    }


    internal static double ComputeTriangleLocalAllowanceMm(DemandFieldIndex index, TinTextureField tinField, ReadOnlySpan<(long Ix, long Iy)> cells, int cellCount, double uMin, double uMax, double vMin, double vMax, double absHeight, double errorAllowanceMm)
        => TinGreedyEntryAndScanline.ComputeTriangleLocalAllowanceMm(index, tinField, cells, cellCount, errorAllowanceMm);

    internal static double ComputeTriangleLocalAllowanceMm(
        DemandFieldIndex index,
        TinTextureField tinField,
        ReadOnlySpan<(long Ix, long Iy)> cells,
        int cellCount,
        double errorAllowanceMm)
    {
        double allow = Math.Max(1e-7, errorAllowanceMm);
        double floorAllow = Math.Max(1e-7, Math.Min(allow, tinField.MinLookupAllowMm));
        if (allow <= floorAllow + 1e-15)
        {
            return allow;
        }

        if (cellCount <= 0 || cellCount > cells.Length)
        {
            // Non-enumerable or empty cell support: never pass null relFrac or relax known .15 lookup tightening.
            return floorAllow;
        }

        int w = index.Width;
        int h = index.Height;
        for (int ci = 0; ci < cellCount; ci++)
        {
            (long ix, long iy) = cells[ci];
            for (int oy = -1; oy <= 2; oy++)
            {
                int wy = TinStage2SubCellPolisher.WrapTexelCoord(iy + oy, h);
                for (int ox = -1; ox <= 2; ox++)
                {
                    int wx = TinStage2SubCellPolisher.WrapTexelCoord(ix + ox, w);
                    double a = tinField.LocalAllowanceAtTexel(wx, wy);
                    if (a < allow)
                    {
                        allow = a;
                        if (allow <= floorAllow + 1e-15)
                        {
                            return Math.Max(1e-7, allow);
                        }
                    }
                }
            }
        }

        return Math.Max(1e-7, allow);
    }

    internal static double ComputeLeafMinLocalAllowance(DataDependentTinMesh mesh, 
        DemandFieldIndex index,
        ReadOnlySpan<(long Ix, long Iy)> cells,
        int cellCount,
        double errorAllowanceMm) =>
        TinGreedyEntryAndScanline.ComputeTriangleLocalAllowanceMm(index, mesh._tinField, cells, cellCount, errorAllowanceMm);

    internal static double SampleStage2ScalarAtTexelCoord(DataDependentTinMesh mesh, TextureField field, double qx, double qy, double invW, double invH, ref int sampleEvaluations)
    {
        if (!mesh._directUvSampling)
        {
            sampleEvaluations++;
            return field.SampleRepeatSmooth((qx + 0.5) * invW, (qy + 0.5) * invH);
        }

        return mesh._tinField.Sample(qx, qy, ref sampleEvaluations).S;
    }

    internal static DataDependentTinMesh.SubCellScanlinePlan PrepareSubCellScanlinePlan(Vec2 p0, Vec2 p1, Vec2 p2, long ix0, long iy0)
    {
        if (!double.IsFinite(p0.X) || !double.IsFinite(p0.Y) ||
            !double.IsFinite(p1.X) || !double.IsFinite(p1.Y) ||
            !double.IsFinite(p2.X) || !double.IsFinite(p2.Y))
        {
            return DataDependentTinMesh.SubCellScanlinePlan.Unpruned;
        }

        double dx1 = p1.X - p0.X;
        double dy1 = p1.Y - p0.Y;
        double dx2 = p2.X - p0.X;
        double dy2 = p2.Y - p0.Y;
        double denom = (dx1 * dy2) - (dy1 * dx2);
        double absDenom = Math.Abs(denom);
        if (!double.IsFinite(denom) || absDenom <= 1e-18)
        {
            return DataDependentTinMesh.SubCellScanlinePlan.Unpruned;
        }

        double ix0d = ix0;
        double iy0d = iy0;
        double invDenom = 1.0 / denom;
        double a1 = dy2 * invDenom;
        double a2 = -dy1 * invDenom;
        double a0 = -(a1 + a2);
        double baseDx = ix0d - p0.X;
        double baseDy = iy0d - p0.Y;
        if (!double.IsFinite(invDenom) || !double.IsFinite(a0) || !double.IsFinite(a1) || !double.IsFinite(a2) ||
            !double.IsFinite(baseDx) || !double.IsFinite(baseDy))
        {
            return DataDependentTinMesh.SubCellScanlinePlan.Unpruned;
        }

        const double SafetyUlp = 64.0 * 1.1102230246251565e-16;
        double magX = Math.Max(1.0, Math.Max(Math.Abs(ix0d), Math.Max(Math.Abs(p0.X), Math.Max(Math.Abs(p1.X), Math.Abs(p2.X)))));
        double magY = Math.Max(1.0, Math.Max(Math.Abs(iy0d), Math.Max(Math.Abs(p0.Y), Math.Max(Math.Abs(p1.Y), Math.Abs(p2.Y)))));
        double absInvDenom = Math.Abs(invDenom);
        double maxAbsDx = Math.Abs(baseDx) + 2.0;
        double maxAbsDy = Math.Abs(baseDy) + 2.0;
        double numScale = (maxAbsDx * (Math.Abs(dy1) + Math.Abs(dy2))) + (maxAbsDy * (Math.Abs(dx1) + Math.Abs(dx2)));
        double errCoord = SafetyUlp * ((magX * (Math.Abs(a1) + Math.Abs(a2))) + (magY * (Math.Abs(dx1) + Math.Abs(dx2)) * absInvDenom));
        double errNum = SafetyUlp * ((numScale * absInvDenom) + 1.0 + Math.Abs(a1) + Math.Abs(a2));
        double baryPad = errCoord + errNum;
        if (!double.IsFinite(baryPad) || baryPad > 1e-3)
        {
            return DataDependentTinMesh.SubCellScanlinePlan.Unpruned;
        }

        double tMinY = Math.Min(p0.Y, Math.Min(p1.Y, p2.Y));
        double tMaxY = Math.Max(p0.Y, Math.Max(p1.Y, p2.Y));
        double spanY = tMaxY - tMinY;
        double baryThresh = 1e-12 + baryPad;
        double padY = Math.Max(4e-12, (4.0 * baryThresh * Math.Max(1.0, spanY)) + (SafetyUlp * magY));
        if (!double.IsFinite(padY))
        {
            return DataDependentTinMesh.SubCellScanlinePlan.Unpruned;
        }

        double rawKyLo = Math.Ceiling(((tMinY - iy0d) - padY) * 8.0);
        double rawKyHi = Math.Floor(((tMaxY - iy0d) + padY) * 8.0);
        if (!double.IsFinite(rawKyLo) || !double.IsFinite(rawKyHi))
        {
            return DataDependentTinMesh.SubCellScanlinePlan.Unpruned;
        }

        if (rawKyLo > 8.0 || rawKyHi < 0.0 || rawKyLo > rawKyHi)
        {
            return DataDependentTinMesh.SubCellScanlinePlan.Empty;
        }

        // Range is already proven finite and inside [0.0, 8.0] in double before casting to int.
        int kyLo = rawKyLo <= 0.0 ? 0 : (int)rawKyLo;
        int kyHi = rawKyHi >= 8.0 ? 8 : (int)rawKyHi;
        return new DataDependentTinMesh.SubCellScanlinePlan(
            UsePruning: true,
            KyLo: kyLo,
            KyHi: kyHi,
            BaseDx: baseDx,
            Dx1: dx1,
            Dy1: dy1,
            Dx2: dx2,
            Dy2: dy2,
            InvDenom: invDenom,
            A0: a0,
            A1: a1,
            A2: a2,
            BarycentricPad: baryPad);
    }

    internal static void ComputeSubCellRowInterval(
        in DataDependentTinMesh.SubCellScanlinePlan plan,
        Vec2 p0,
        double qy,
        out int kxLo,
        out int kxHi)
    {
        kxLo = 0;
        kxHi = 8;
        if (!plan.UsePruning)
        {
            return;
        }

        if (plan.KyLo > plan.KyHi)
        {
            kxLo = 1;
            kxHi = 0;
            return;
        }

        double dqy = qy - p0.Y;
        double c1 = ((plan.BaseDx * plan.Dy2) - (dqy * plan.Dx2)) * plan.InvDenom;
        double c2 = ((plan.Dx1 * dqy) - (plan.Dy1 * plan.BaseDx)) * plan.InvDenom;
        double cSum = c1 + c2;
        if (!double.IsFinite(dqy) || !double.IsFinite(c1) || !double.IsFinite(c2) || !double.IsFinite(cSum))
        {
            return;
        }

        double thresh = 1e-12 + plan.BarycentricPad;
        TinGreedyEntryAndScanline.ClampLatticeRowInterval(plan.A1, -thresh - c1, ref kxLo, ref kxHi);
        if (kxLo <= kxHi)
        {
            TinGreedyEntryAndScanline.ClampLatticeRowInterval(plan.A2, -thresh - c2, ref kxLo, ref kxHi);
        }

        if (kxLo <= kxHi)
        {
            TinGreedyEntryAndScanline.ClampLatticeRowInterval(plan.A0, -1.0 - thresh + cSum, ref kxLo, ref kxHi);
        }
    }

    internal static void ClampLatticeRowInterval(double a, double rhs, ref int kxLo, ref int kxHi)
    {
        const double SafetyUlp = 64.0 * 1.1102230246251565e-16;
        if (!double.IsFinite(a) || !double.IsFinite(rhs))
        {
            return;
        }

        if (a > 1e-30)
        {
            double uMin = rhs / a;
            if (!double.IsFinite(uMin))
            {
                return;
            }

            double padU = Math.Max(1e-12, SafetyUlp * Math.Max(1.0, Math.Abs(uMin)));
            double rawLo = Math.Ceiling((uMin - padU) * 8.0);
            if (!double.IsFinite(rawLo))
            {
                return;
            }

            if (rawLo > kxHi)
            {
                kxLo = 1;
                kxHi = 0;
                return;
            }

            if (rawLo > kxLo)
            {
                // Guaranteed finite integral double strictly inside (0.0, 8.0].
                kxLo = (int)rawLo;
            }
        }
        else if (a < -1e-30)
        {
            double uMax = rhs / a;
            if (!double.IsFinite(uMax))
            {
                return;
            }

            double padU = Math.Max(1e-12, SafetyUlp * Math.Max(1.0, Math.Abs(uMax)));
            double rawHi = Math.Floor((uMax + padU) * 8.0);
            if (!double.IsFinite(rawHi))
            {
                return;
            }

            if (rawHi < kxLo)
            {
                kxLo = 1;
                kxHi = 0;
                return;
            }

            if (rawHi < kxHi)
            {
                // Guaranteed finite integral double strictly inside [0.0, 8.0).
                kxHi = (int)rawHi;
            }
        }
        else if (0.0 < rhs - 1e-15)
        {
            kxLo = 1;
            kxHi = 0;
        }
    }
}
