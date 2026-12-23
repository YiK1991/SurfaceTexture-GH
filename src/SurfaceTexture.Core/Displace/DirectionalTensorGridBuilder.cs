using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Structure tensor sampling and symmetric eigendecomposition for directional routing.</summary>
internal static class DirectionalTensorGridBuilder
{
    internal static DirectionalTensorGrid.TensorGrid BuildTensorGrid(
        TextureField field,
        SpatialProjectionPlacement placement,
        double uMin,
        double uMax,
        double vMin,
        double vMax)
    {
        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;

        long reqKx0 = (long)Math.Floor(uMin * w) - 1L;
        long reqKx1 = (long)Math.Ceiling(uMax * w) + 1L;
        long reqKy0 = (long)Math.Floor(vMin * h) - 1L;
        long reqKy1 = (long)Math.Ceiling(vMax * h) + 1L;
        long spanW = Math.Max(4L, reqKx1 - reqKx0 + 1L);
        long spanH = Math.Max(4L, reqKy1 - reqKy0 + 1L);

        bool periodicWrap = ((uMax - uMin) >= 1.0 - 1e-12 && (vMax - vMin) >= 1.0 - 1e-12) ||
                            spanW > w + 4L ||
                            spanH > h + 4L;
        long kx0 = periodicWrap ? 0L : reqKx0;
        long ky0 = periodicWrap ? 0L : reqKy0;
        int gridW = periodicWrap ? w : (int)spanW;
        int gridH = periodicWrap ? h : (int)spanH;

        const int smoothPad = 2;
        int padW = gridW + (smoothPad * 2);
        int padH = gridH + (smoothPad * 2);
        int padCount = padW * padH;

        var jxx = new double[padCount];
        var jxy = new double[padCount];
        var jyy = new double[padCount];
        var hxxArr = new double[gridW * gridH];
        var hxyArr = new double[gridW * gridH];
        var hyyArr = new double[gridW * gridH];

        double dx = placement.PeriodU / w;
        double dy = placement.PeriodV / h;
        double inv2Dx = 0.5 / dx;
        double inv2Dy = 0.5 / dy;
        double invDx2 = 1.0 / (dx * dx);
        double invDy2 = 1.0 / (dy * dy);
        double inv4DxDy = 0.25 / (dx * dy);

        for (int py = 0; py < padH; py++)
        {
            long iy = ky0 - smoothPad + py;
            int ym = DirectionalPolygonMesher.WrapIndex(iy - 1L, h) * w;
            int y0 = DirectionalPolygonMesher.WrapIndex(iy, h) * w;
            int yp = DirectionalPolygonMesher.WrapIndex(iy + 1L, h) * w;

            for (int px = 0; px < padW; px++)
            {
                long ix = kx0 - smoothPad + px;
                int xm = DirectionalPolygonMesher.WrapIndex(ix - 1L, w);
                int x0 = DirectionalPolygonMesher.WrapIndex(ix, w);
                int xp = DirectionalPolygonMesher.WrapIndex(ix + 1L, w);

                double c = samples[y0 + x0];
                double l = samples[y0 + xm];
                double r = samples[y0 + xp];
                double u = samples[ym + x0];
                double d = samples[yp + x0];

                double gx = (r - l) * inv2Dx;
                double gy = (d - u) * inv2Dy;

                int pIdx = (py * padW) + px;
                jxx[pIdx] = gx * gx;
                jxy[pIdx] = gx * gy;
                jyy[pIdx] = gy * gy;

                int gxLocal = px - smoothPad;
                int gyLocal = py - smoothPad;
                if (gxLocal >= 0 && gxLocal < gridW && gyLocal >= 0 && gyLocal < gridH)
                {
                    int gIdx = (gyLocal * gridW) + gxLocal;
                    hxxArr[gIdx] = (r - (2.0 * c) + l) * invDx2;
                    hyyArr[gIdx] = (d - (2.0 * c) + u) * invDy2;
                    double ul = samples[ym + xm];
                    double ur = samples[ym + xp];
                    double dl = samples[yp + xm];
                    double dr = samples[yp + xp];
                    hxyArr[gIdx] = (dr - dl - ur + ul) * inv4DxDy;
                }
            }
        }

        // Separable [1, 4, 6, 4, 1]/16 Gaussian smoothing on structure tensor components.
        var tmpXx = new double[gridH * padW];
        var tmpXy = new double[gridH * padW];
        var tmpYy = new double[gridH * padW];

        for (int gyLocal = 0; gyLocal < gridH; gyLocal++)
        {
            int py = gyLocal + smoothPad;
            for (int px = 0; px < padW; px++)
            {
                double sxx = 0.0;
                double sxy = 0.0;
                double syy = 0.0;
                for (int k = -2; k <= 2; k++)
                {
                    double weight = k switch { -2 or 2 => 1.0 / 16.0, -1 or 1 => 4.0 / 16.0, _ => 6.0 / 16.0 };
                    int srcIdx = ((py + k) * padW) + px;
                    sxx += weight * jxx[srcIdx];
                    sxy += weight * jxy[srcIdx];
                    syy += weight * jyy[srcIdx];
                }

                int dstIdx = (gyLocal * padW) + px;
                tmpXx[dstIdx] = sxx;
                tmpXy[dstIdx] = sxy;
                tmpYy[dstIdx] = syy;
            }
        }

        var cells = new DirectionalTensorGrid.TensorSample[gridW * gridH];
        for (int gyLocal = 0; gyLocal < gridH; gyLocal++)
        {
            int srcRow = gyLocal * padW;
            int dstRow = gyLocal * gridW;
            for (int gxLocal = 0; gxLocal < gridW; gxLocal++)
            {
                int px = gxLocal + smoothPad;
                double sxx = 0.0;
                double sxy = 0.0;
                double syy = 0.0;
                for (int k = -2; k <= 2; k++)
                {
                    double weight = k switch { -2 or 2 => 1.0 / 16.0, -1 or 1 => 4.0 / 16.0, _ => 6.0 / 16.0 };
                    int srcIdx = srcRow + px + k;
                    sxx += weight * tmpXx[srcIdx];
                    sxy += weight * tmpXy[srcIdx];
                    syy += weight * tmpYy[srcIdx];
                }

                DecomposeSymmetricTensor(sxx, sxy, syy, out double l1, out double l2, out double nx, out double ny);
                double tr = l1 + l2;
                double coh = tr > 1e-18 ? Math.Pow((l1 - l2) / tr, 2.0) : 0.0;
                double tx = -ny;
                double ty = nx;

                int gIdx = dstRow + gxLocal;
                double kPerp = (nx * nx * hxxArr[gIdx]) + (2.0 * nx * ny * hxyArr[gIdx]) + (ny * ny * hyyArr[gIdx]);
                double kPara = (tx * tx * hxxArr[gIdx]) + (2.0 * tx * ty * hxyArr[gIdx]) + (ty * ty * hyyArr[gIdx]);
                cells[gIdx] = new DirectionalTensorGrid.TensorSample(sxx, sxy, syy, coh, nx, ny, kPerp, kPara);
            }
        }

        return new DirectionalTensorGrid.TensorGrid(kx0, ky0, gridW, gridH, w, h, periodicWrap, placement.PeriodU, placement.PeriodV, cells);
    }

    internal static bool IsInsideSingleCatmullRomCell(TextureField field, double uMin, double uMax, double vMin, double vMax)
    {
        double x0 = (uMin * field.Width) - 0.5;
        double x1 = (uMax * field.Width) - 0.5;
        double y0 = (vMin * field.Height) - 0.5;
        double y1 = (vMax * field.Height) - 0.5;
        long ix0 = (long)Math.Floor(x0 + 1e-12);
        long ix1 = (long)Math.Floor(x1 - 1e-12);
        long iy0 = (long)Math.Floor(y0 + 1e-12);
        long iy1 = (long)Math.Floor(y1 - 1e-12);
        return ix0 == ix1 && iy0 == iy1;
    }


    internal static void DecomposeSymmetricTensor(
        double sxx,
        double sxy,
        double syy,
        out double l1,
        out double l2,
        out double nx,
        out double ny)
    {
        double trace = sxx + syy;
        double diff = sxx - syy;
        double disc = Math.Sqrt(Math.Max(0.0, (diff * diff) + (4.0 * sxy * sxy)));
        l1 = 0.5 * (trace + disc);
        l2 = 0.5 * (trace - disc);

        if (Math.Abs(sxy) > 1e-18)
        {
            double vx = l1 - syy;
            double vy = sxy;
            double len = Math.Sqrt((vx * vx) + (vy * vy));
            if (len > 1e-18)
            {
                nx = vx / len;
                ny = vy / len;
                return;
            }
        }

        if (sxx >= syy)
        {
            nx = 1.0;
            ny = 0.0;
        }
        else
        {
            nx = 0.0;
            ny = 1.0;
        }
    }
}
