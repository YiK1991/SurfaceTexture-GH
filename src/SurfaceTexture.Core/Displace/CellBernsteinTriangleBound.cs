using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Triangle-bound Bernstein certification entry points that depend on exact-1D strip construction.</summary>
internal static class CellBernsteinTriangleBound
{
    internal static bool TryEvaluateTriangleBoundMm(
        TextureField tex, double absWeightedHeight, double allowanceModelUnits,
        double u0, double v0, double u1, double v1, double u2, double v2, out double boundMm)
    {
        boundMm = double.PositiveInfinity;
        if (!double.IsFinite(absWeightedHeight) || absWeightedHeight < 0.0 ||
            !double.IsFinite(allowanceModelUnits) || allowanceModelUnits < 0.0 ||
            !double.IsFinite(u0) || !double.IsFinite(v0) || !double.IsFinite(u1) ||
            !double.IsFinite(v1) || !double.IsFinite(u2) || !double.IsFinite(v2))
        {
            return false;
        }

        double s0 = tex.SampleRepeatSmooth(u0, v0);
        double s1 = tex.SampleRepeatSmooth(u1, v1);
        double s2 = tex.SampleRepeatSmooth(u2, v2);
        if (!double.IsFinite(s0) || !double.IsFinite(s1) || !double.IsFinite(s2))
        {
            return false;
        }

        int w = tex.Width, h = tex.Height;
        double tu0 = Math.Floor(u0), tu1 = Math.Floor(u1), tu2 = Math.Floor(u2);
        double tv0 = Math.Floor(v0), tv1 = Math.Floor(v1), tv2 = Math.Floor(v2);
        double baseTu = Math.Min(tu0, Math.Min(tu1, tu2));
        double baseTv = Math.Min(tv0, Math.Min(tv1, tv2));

        // Same-branch fractional-first local origin mapping matching SampleRepeatSmooth bit-for-bit on same-tile triangles,
        // widened by conservative binary64 rounding slack (padX, padY) to enclose dual branches across ULP/seam straddles.
        var p0 = new Vec2((((u0 - tu0) * w) - 0.5) + ((tu0 - baseTu) * w), (((v0 - tv0) * h) - 0.5) + ((tv0 - baseTv) * h));
        var p1 = new Vec2((((u1 - tu1) * w) - 0.5) + ((tu1 - baseTu) * w), (((v1 - tv1) * h) - 0.5) + ((tv1 - baseTv) * h));
        var p2 = new Vec2((((u2 - tu2) * w) - 0.5) + ((tu2 - baseTu) * w), (((v2 - tv2) * h) - 0.5) + ((tv2 - baseTv) * h));

        double maxAbsU = Math.Max(1.0, Math.Max(Math.Abs(u0), Math.Max(Math.Abs(u1), Math.Abs(u2))));
        double maxAbsV = Math.Max(1.0, Math.Max(Math.Abs(v0), Math.Max(Math.Abs(v1), Math.Abs(v2))));
        double padX = (32.0 * CellBernsteinCertificate.DoubleUlp(maxAbsU) * w) + (32.0 * CellBernsteinCertificate.DoubleUlp(w));
        double padY = (32.0 * CellBernsteinCertificate.DoubleUlp(maxAbsV) * h) + (32.0 * CellBernsteinCertificate.DoubleUlp(h));
        if (!double.IsFinite(padX) || !double.IsFinite(padY) || padX >= 0.25 || padY >= 0.25)
        {
            return false;
        }

        double minX = Math.Min(p0.X, Math.Min(p1.X, p2.X)), maxX = Math.Max(p0.X, Math.Max(p1.X, p2.X));
        double minY = Math.Min(p0.Y, Math.Min(p1.Y, p2.Y)), maxY = Math.Max(p0.Y, Math.Max(p1.Y, p2.Y));
        if (!double.IsFinite(minX) || !double.IsFinite(maxX) || !double.IsFinite(minY) || !double.IsFinite(maxY))
        {
            return false;
        }

        if ((maxX - minX) > 256.0 || (maxY - minY) > 256.0 ||
            (((maxX - minX) + 2.0) * ((maxY - minY) + 2.0)) > 256.0)
        {
            double minU = Math.Min(u0, Math.Min(u1, u2)), maxU = Math.Max(u0, Math.Max(u1, u2));
            double minV = Math.Min(v0, Math.Min(v1, v2)), maxV = Math.Max(v0, Math.Max(v1, v2));
            tex.SampleRepeatRangeExact(minU - (padX / w), maxU + (padX / w), minV - (padY / h), maxV + (padY / h), out double bMin, out double bMax, out _);
            if (double.IsFinite(bMin) && double.IsFinite(bMax))
            {
                double eLo = Math.Min(bMin, Math.Min(s0, Math.Min(s1, s2)));
                double eHi = Math.Max(bMax, Math.Max(s0, Math.Max(s1, s2)));
                double epsBox = 256e-15 * Math.Max(1.0, Math.Max(Math.Abs(eLo), Math.Abs(eHi)));
                double boxMm = absWeightedHeight * (Math.Max(0.0, eHi - eLo) + epsBox);
                if (boxMm <= allowanceModelUnits) { boundMm = boxMm; return true; }
            }

            if (Exact1DStripBuilder.TryDetectExact1DAxis(tex, out bool variesAlongV))
            {
                if (variesAlongV && (maxY - minY) <= 256.0)
                {
                    double invX = 0.5 / Math.Max(1e-9, maxX - minX);
                    p0 = new Vec2(0.25 + ((p0.X - minX) * invX), p0.Y);
                    p1 = new Vec2(0.25 + ((p1.X - minX) * invX), p1.Y);
                    p2 = new Vec2(0.25 + ((p2.X - minX) * invX), p2.Y);
                    minX = 0.25; maxX = 0.75;
                }
                else if (!variesAlongV && (maxX - minX) <= 256.0)
                {
                    double invY = 0.5 / Math.Max(1e-9, maxY - minY);
                    p0 = new Vec2(p0.X, 0.25 + ((p0.Y - minY) * invY));
                    p1 = new Vec2(p1.X, 0.25 + ((p1.Y - minY) * invY));
                    p2 = new Vec2(p2.X, 0.25 + ((p2.Y - minY) * invY));
                    minY = 0.25; maxY = 0.75;
                }
            }

            if ((maxX - minX) > 256.0 || (maxY - minY) > 256.0) return false;
        }

        bool sameTileU = tu0 == tu1 && tu1 == tu2;
        bool sameTileV = tv0 == tv1 && tv1 == tv2;
        long clampIxLo = sameTileU ? (long)Math.Floor(minX) : long.MinValue;
        long clampIxHi = long.MaxValue;
        long clampIyLo = sameTileV ? (long)Math.Floor(minY) : long.MinValue;
        long clampIyHi = long.MaxValue;
        Span<(long Ix, long Iy)> stackScratch = stackalloc (long, long)[256];
        Span<(long Ix, long Iy)> scratch = (((maxX - minX) + 2.0) * ((maxY - minY) + 2.0)) > 256.0
            ? new (long, long)[2048]
            : stackScratch;
        int cellCount = StructuredTexelCellRange.EnumerateTriangleCells(
            p0, p1, p2, scratch, tex.SamplesSpan, w, h, out double triMinS, out double triMaxS, padX, padY,
            clampIxLo, clampIxHi, clampIyLo, clampIyHi);
        if (cellCount <= 0 || !double.IsFinite(triMinS) || !double.IsFinite(triMaxS))
        {
            return false;
        }

        double envLo = Math.Min(triMinS, Math.Min(s0, Math.Min(s1, s2)));
        double envHi = Math.Max(triMaxS, Math.Max(s0, Math.Max(s1, s2)));
        double epsFp = 256e-15 * Math.Max(1.0, Math.Max(Math.Abs(envLo), Math.Abs(envHi)));
        boundMm = absWeightedHeight * (Math.Max(0.0, envHi - envLo) + epsFp);
        if (boundMm <= allowanceModelUnits || cellCount > scratch.Length)
        {
            return double.IsFinite(boundMm);
        }

        double bernstein = CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(
            tex, p0, p1, p2, s0, s1, s2, scratch, cellCount, absWeightedHeight, allowanceModelUnits, padX, padY);
        if (double.IsFinite(bernstein) && bernstein < boundMm)
        {
            boundMm = bernstein;
        }

        return double.IsFinite(boundMm);
    }

    internal static DemandMeshResult? TryBuildCertifiedConstantQuad(
        TextureField field, SpatialProjectionPlacement placement, TextureNeutral neutral,
        double height, double allowMm, double uMin, double uMax, double vMin, double vMax)
    {
        double absH = Math.Abs(height), shift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0, tol = Math.Min(1e-9, allowMm);
        if (!TryEvaluateTriangleBoundMm(field, absH, tol, uMin, vMin, uMax, vMin, uMax, vMax, out double b0) || b0 > tol ||
            !TryEvaluateTriangleBoundMm(field, absH, tol, uMin, vMin, uMax, vMax, uMin, vMax, out double b1) || b1 > tol)
            return null;
        DemandMeshVertex Mk(double u, double v) { (double x, double y) = TextureGeometryMapping.TileToPhysical(placement, u, v); return new(x, y, height * (field.SampleRepeatSmooth(u, v) - shift), u, v); }
        var verts = new[] { Mk(uMin, vMin), Mk(uMax, vMin), Mk(uMax, vMax), Mk(uMin, vMax) };
        var tris = new[] { new DemandMeshTriangle(0, 1, 2), new DemandMeshTriangle(0, 2, 3) };
        int evals = 4;
        double obs = Math.Max(Exact1DStripBuilder.MeasureTriangleBarycentricErrorMm(field, height, shift, verts, tris[0], ref evals),
            Exact1DStripBuilder.MeasureTriangleBarycentricErrorMm(field, height, shift, verts, tris[1], ref evals));
        double cert = Math.Max(b0, b1);
        if (!double.IsFinite(obs) || obs > cert + 1e-12 || Math.Max(cert, obs) > tol) return null;
        double bound = Math.Max(cert, obs);
        var regs = new[] { new TextureDemandRegion(uMin, uMax, vMin, vMax, TextureDemandKind.Constant, bound, obs, 0.0) };
        var metrics = new DemandMeshMetrics(1, 1, 1, 0, 0, 0, 4, 2, 0, 1, 0, 0, 0, evals, 0, bound, obs, 0.0, 0.0, 0.0, 0.0, 0.0);
        return new DemandMeshResult(regs, verts, tris, metrics);
    }
}
