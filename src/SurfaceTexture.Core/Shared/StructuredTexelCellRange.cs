using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Texel-cell enumeration, clipping and tight slice range evaluation.</summary>
internal static class StructuredTexelCellRange
{
    /// <summary>
    /// Expands a row's exact x-extent by the intersection of edge <c>pa -> pb</c> with the horizontal
    /// line <c>y = yLine</c>. Guarded by <c>|dy| &lt; 1e-12</c> and <c>[0,1]</c> parameter range, so an
    /// intersection outside the segment never expands the bound. Purely a conservative bound: the
    /// subsequent <c>ClipTriAgainstEdge</c> sweep still evaluates every candidate cell exactly.
    /// </summary>
    private static void ExpandRowBoundAtLine(
        Vec2 pa,
        Vec2 pb,
        double yLine,
        ref double rowMinX,
        ref double rowMaxX)
    {
        double dy = pb.Y - pa.Y;
        if (Math.Abs(dy) < 1e-12)
        {
            return;
        }

        double t = (yLine - pa.Y) / dy;
        if (t < 0.0 || t > 1.0)
        {
            return;
        }

        double x = pa.X + (t * (pb.X - pa.X));
        if (x < rowMinX)
        {
            rowMinX = x;
        }

        if (x > rowMaxX)
        {
            rowMaxX = x;
        }
    }

    internal static int EnumerateTriangleCells(
        Vec2 p0, Vec2 p1, Vec2 p2,
        Span<(long Ix, long Iy)> scratch, ReadOnlySpan<double> samples, int w, int h,
        out double triMinS, out double triMaxS, double padX = -1.0, double padY = -1.0,
        long clampIxLo = long.MinValue, long clampIxHi = long.MaxValue,
        long clampIyLo = long.MinValue, long clampIyHi = long.MaxValue)
    {
        if (w <= 0 || h <= 0 ||
            !double.IsFinite(p0.X) || !double.IsFinite(p0.Y) ||
            !double.IsFinite(p1.X) || !double.IsFinite(p1.Y) ||
            !double.IsFinite(p2.X) || !double.IsFinite(p2.Y))
        {
            triMinS = double.NaN;
            triMaxS = double.NaN;
            return 0;
        }

        double effPadX = padX >= 0.0 ? padX : CellBernsteinCertificate.ComputeDefaultTexelPad(p0.X, p1.X, p2.X, w);
        double effPadY = padY >= 0.0 ? padY : CellBernsteinCertificate.ComputeDefaultTexelPad(p0.Y, p1.Y, p2.Y, h);
        if (!double.IsFinite(effPadX) || !double.IsFinite(effPadY))
        {
            triMinS = double.NaN;
            triMaxS = double.NaN;
            return 0;
        }

        triMinS = double.PositiveInfinity;
        triMaxS = double.NegativeInfinity;
        double minX = Math.Min(p0.X, Math.Min(p1.X, p2.X));
        double maxX = Math.Max(p0.X, Math.Max(p1.X, p2.X));
        double minY = Math.Min(p0.Y, Math.Min(p1.Y, p2.Y));
        double maxY = Math.Max(p0.Y, Math.Max(p1.Y, p2.Y));

        long iyLo = Math.Max(clampIyLo, (long)Math.Floor(minY - effPadY));
        long iyHi = Math.Min(clampIyHi, (long)Math.Floor(maxY + effPadY));
        long ixLoAll = Math.Max(clampIxLo, (long)Math.Floor(minX - effPadX));
        long ixHiAll = Math.Min(clampIxHi, (long)Math.Floor(maxX + effPadX));
        double rowPad = Math.Max(1e-9, effPadX);
        double rowVertexEps = Math.Max(1e-12, effPadY);

        int count = 0;
        Span<Vec2> poly = stackalloc Vec2[8];
        Span<Vec2> temp = stackalloc Vec2[8];

        for (long iy = iyLo; iy <= iyHi; iy++)
        {
            double cellY0 = iy - effPadY;
            double cellY1 = iy + 1.0 + effPadY;
            double rowMinX = double.PositiveInfinity;
            double rowMaxX = double.NegativeInfinity;

            if (p0.Y >= cellY0 - rowVertexEps && p0.Y <= cellY1 + rowVertexEps)
            {
                rowMinX = Math.Min(rowMinX, p0.X);
                rowMaxX = Math.Max(rowMaxX, p0.X);
            }

            if (p1.Y >= cellY0 - rowVertexEps && p1.Y <= cellY1 + rowVertexEps)
            {
                rowMinX = Math.Min(rowMinX, p1.X);
                rowMaxX = Math.Max(rowMaxX, p1.X);
            }

            if (p2.Y >= cellY0 - rowVertexEps && p2.Y <= cellY1 + rowVertexEps)
            {
                rowMinX = Math.Min(rowMinX, p2.X);
                rowMaxX = Math.Max(rowMaxX, p2.X);
            }

            ExpandRowBoundAtLine(p0, p1, cellY0, ref rowMinX, ref rowMaxX);
            ExpandRowBoundAtLine(p0, p1, cellY1, ref rowMinX, ref rowMaxX);
            ExpandRowBoundAtLine(p1, p2, cellY0, ref rowMinX, ref rowMaxX);
            ExpandRowBoundAtLine(p1, p2, cellY1, ref rowMinX, ref rowMaxX);
            ExpandRowBoundAtLine(p2, p0, cellY0, ref rowMinX, ref rowMaxX);
            ExpandRowBoundAtLine(p2, p0, cellY1, ref rowMinX, ref rowMaxX);

            long rowIxLo = rowMinX is double.PositiveInfinity
                ? ixLoAll
                : Math.Max(ixLoAll, (long)Math.Floor(rowMinX - rowPad));
            long rowIxHi = rowMaxX is double.NegativeInfinity
                ? ixLoAll - 1L
                : Math.Min(ixHiAll, (long)Math.Floor(rowMaxX + rowPad));

            for (long ix = rowIxLo; ix <= rowIxHi; ix++)
            {
                int n = ClipTriangleToTexelCell(p0, p1, p2, ix, iy, poly, temp, effPadX, effPadY);
                if (n <= 0) continue;

                EvaluateTightCellSliceRange(
                    samples, w, h, ix, iy, poly.Slice(0, n), effPadX, effPadY, out double lo, out double hi);
                if (lo < triMinS) triMinS = lo;
                if (hi > triMaxS) triMaxS = hi;

                if (count < scratch.Length)
                {
                    scratch[count] = (ix, iy);
                }

                count++;
            }
        }

        return count;
    }

    internal static void EvaluateTightCellSliceRange(
        ReadOnlySpan<double> samples, int w, int h, long ix0, long iy0,
        ReadOnlySpan<Vec2> poly, double padX, double padY, out double cellLo, out double cellHi)
    {
        int x0 = TextureField.WrapIndex(ix0, w), x1 = TextureField.WrapIndex(ix0 + 1L, w);
        int y0 = TextureField.WrapIndex(iy0, h), y1 = TextureField.WrapIndex(iy0 + 1L, h);
        double v00 = samples[(y0 * w) + x0], v10 = samples[(y0 * w) + x1];
        double v01 = samples[(y1 * w) + x0], v11 = samples[(y1 * w) + x1];
        double lo = Math.Min(Math.Min(v00, v10), Math.Min(v01, v11));
        double hi = Math.Max(Math.Max(v00, v10), Math.Max(v01, v11));
        cellLo = lo;
        cellHi = hi;
        if (hi <= lo || poly.Length <= 0) return;

        double uMin = 1.0, uMax = 0.0, vMin = 1.0, vMax = 0.0;
        for (int i = 0; i < poly.Length; i++)
        {
            double ux = Math.Clamp(poly[i].X - ix0, 0.0, 1.0);
            double vy = Math.Clamp(poly[i].Y - iy0, 0.0, 1.0);
            if (ux < uMin) uMin = ux;
            if (ux > uMax) uMax = ux;
            if (vy < vMin) vMin = vy;
            if (vy > vMax) vMax = vy;
        }

        double uLo = Math.Max(0.0, uMin - Math.Max(0.0, padX));
        double uHi = Math.Min(1.0, uMax + Math.Max(0.0, padX));
        double vLo = Math.Max(0.0, vMin - Math.Max(0.0, padY));
        double vHi = Math.Min(1.0, vMax + Math.Max(0.0, padY));
        if (uHi > 1e-6 && uLo < 1.0 - 1e-6 &&
            vHi > 1e-6 && vLo < 1.0 - 1e-6)
        {
            return;
        }

        Span<int> wx = stackalloc int[4] { TextureField.WrapIndex(ix0 - 1L, w), x0, x1, TextureField.WrapIndex(ix0 + 2L, w) };
        Span<int> wy = stackalloc int[4] { TextureField.WrapIndex(iy0 - 1L, h), y0, y1, TextureField.WrapIndex(iy0 + 2L, h) };
        Span<double> b = stackalloc double[16];
        CellBernsteinCertificate.BuildCellBezier4x4(samples, w, wx, wy, b);

        double maxDu = 0.0, maxDv = 0.0;
        for (int q = 0; q < 4; q++)
            for (int p = 0; p < 3; p++)
            {
                double du = Math.Abs(b[(q * 4) + p + 1] - b[(q * 4) + p]);
                if (du > maxDu) maxDu = du;
            }
        for (int q = 0; q < 3; q++)
            for (int p = 0; p < 4; p++)
            {
                double dv = Math.Abs(b[((q + 1) * 4) + p] - b[(q * 4) + p]);
                if (dv > maxDv) maxDv = dv;
            }

        double eMin = lo, eMax = hi, lip = 0.0;
        if (uHi <= 1e-6 || uLo >= 1.0 - 1e-6)
        {
            int col = uHi <= 1e-6 ? 0 : 3;
            lip = 3.0 * (col == 0 ? uHi : (1.0 - uLo)) * maxDu;
            if (vHi <= 1e-6) { eMin = eMax = b[col]; lip += 3.0 * vHi * maxDv; }
            else if (vLo >= 1.0 - 1e-6) { eMin = eMax = b[12 + col]; lip += 3.0 * (1.0 - vLo) * maxDv; }
            else
            {
                eMin = Math.Min(Math.Min(b[col], b[4 + col]), Math.Min(b[8 + col], b[12 + col]));
                eMax = Math.Max(Math.Max(b[col], b[4 + col]), Math.Max(b[8 + col], b[12 + col]));
            }
        }
        else
        {
            int rowOff = vHi <= 1e-6 ? 0 : 12;
            lip = 3.0 * (rowOff == 0 ? vHi : (1.0 - vLo)) * maxDv;
            eMin = Math.Min(Math.Min(b[rowOff], b[rowOff + 1]), Math.Min(b[rowOff + 2], b[rowOff + 3]));
            eMax = Math.Max(Math.Max(b[rowOff], b[rowOff + 1]), Math.Max(b[rowOff + 2], b[rowOff + 3]));
        }

        cellLo = Math.Clamp(eMin - lip, lo, hi);
        cellHi = Math.Clamp(eMax + lip, lo, hi);
        if (cellLo > cellHi) cellLo = cellHi;
    }

    internal static int ClipTriangleToTexelCell(
        Vec2 p0, Vec2 p1, Vec2 p2, long ix0, long iy0,
        Span<Vec2> poly, Span<Vec2> clipTmp, double padX = 0.0, double padY = 0.0)
    {
        if (!double.IsFinite(p0.X) || !double.IsFinite(p0.Y) || !double.IsFinite(p1.X) || !double.IsFinite(p1.Y) ||
            !double.IsFinite(p2.X) || !double.IsFinite(p2.Y) || !double.IsFinite(padX) || !double.IsFinite(padY))
            return 0;

        double px = Math.Max(0.0, padX), py = Math.Max(0.0, padY);
        double minX = Math.Min(p0.X, Math.Min(p1.X, p2.X)), maxX = Math.Max(p0.X, Math.Max(p1.X, p2.X));
        double minY = Math.Min(p0.Y, Math.Min(p1.Y, p2.Y)), maxY = Math.Max(p0.Y, Math.Max(p1.Y, p2.Y));
        if (maxX + px < ix0 || minX - px > ix0 + 1.0 || maxY + py < iy0 || minY - py > iy0 + 1.0)
            return 0;

        // Start from exact cell ∩ AABB(T ⊕ [-px,px]×[-py,py]); every point stays inside cell with zero vertexwise clamping.
        double uLo = Math.Max(ix0, minX - px), uHi = Math.Min(ix0 + 1.0, maxX + px);
        double vLo = Math.Max(iy0, minY - py), vHi = Math.Min(iy0 + 1.0, maxY + py);
        if (uLo > uHi) uLo = uHi = Math.Clamp(uLo, ix0, ix0 + 1.0);
        if (vLo > vHi) vLo = vHi = Math.Clamp(vLo, iy0, iy0 + 1.0);
        poly[0] = new Vec2(uLo, vLo);
        poly[1] = new Vec2(uHi, vLo);
        poly[2] = new Vec2(uHi, vHi);
        poly[3] = new Vec2(uLo, vHi);
        int n = 4;

        // Clip against the 3 dilated edge half-spaces of T ⊕ [-px,px]×[-py,py]; skip on degenerate/sliver triangles (conservative).
        double area2 = ((p1.X - p0.X) * (p2.Y - p0.Y)) - ((p1.Y - p0.Y) * (p2.X - p0.X));
        if (Math.Abs(area2) > 1e-18)
        {
            double sgn = area2 > 0.0 ? 1.0 : -1.0;
            n = ClipPolyAgainstDilatedEdge(poly, n, clipTmp, p0, p1, sgn, px, py);
            if (n <= 0) return 0;
            n = ClipPolyAgainstDilatedEdge(poly, n, clipTmp, p1, p2, sgn, px, py);
            if (n <= 0) return 0;
            n = ClipPolyAgainstDilatedEdge(poly, n, clipTmp, p2, p0, sgn, px, py);
            if (n <= 0) return 0;
        }

        while (n < 3) { poly[n] = poly[n - 1]; n++; }
        return n;
    }

    private static int ClipPolyAgainstDilatedEdge(
        Span<Vec2> poly, int n, Span<Vec2> dst, Vec2 a, Vec2 b, double sgn, double px, double py)
    {
        double nx = sgn * (b.Y - a.Y), ny = -sgn * (b.X - a.X);
        double scale = Math.Abs(nx) + Math.Abs(ny);
        if (scale <= 1e-18) return n;
        double rhs = (Math.Abs(nx) * px) + (Math.Abs(ny) * py) + (16e-15 * scale * (1.0 + Math.Abs(a.X) + Math.Abs(a.Y)));
        int outCount = 0;
        Vec2 prev = poly[n - 1];
        double prevF = (nx * (prev.X - a.X)) + (ny * (prev.Y - a.Y)) - rhs;
        bool prevIn = prevF <= 0.0;
        for (int i = 0; i < n; i++)
        {
            Vec2 curr = poly[i];
            double currF = (nx * (curr.X - a.X)) + (ny * (curr.Y - a.Y)) - rhs;
            bool currIn = currF <= 0.0;
            if (currIn != prevIn)
            {
                double denom = currF - prevF;
                if (Math.Abs(denom) <= 1e-15 * scale) return n; // Conservative fallback: keep unclipped polygon.
                double t = Math.Clamp(-prevF / denom, 0.0, 1.0);
                if (outCount >= dst.Length) return n;
                dst[outCount++] = new Vec2(prev.X + (t * (curr.X - prev.X)), prev.Y + (t * (curr.Y - prev.Y)));
            }
            if (currIn)
            {
                if (outCount >= dst.Length) return n;
                dst[outCount++] = curr;
            }
            prev = curr; prevF = currF; prevIn = currIn;
        }
        for (int i = 0; i < outCount; i++) poly[i] = dst[i];
        return outCount;
    }


}
