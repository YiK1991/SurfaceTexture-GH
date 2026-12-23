using System;

namespace SurfaceTexture.Grasshopper.Core;

internal readonly record struct TinSite(
    double X,
    double Y,
    double U,
    double V,
    double S,
    double Z);

internal readonly record struct TinAssessment(
    double ObservedMm,
    double Ratio,
    double BestX,
    double BestY,
    int EdgeHint,
    double CertifiedBoundMm);

/// <summary>
/// Single-image TIN field preserving exact texel-space sampling, round-trip rounding,
/// local feature allowance lookup, and raw/Catmull-Rom residual assessment.
/// </summary>
internal sealed class TinTextureField
{
    private readonly TextureField _field;
    private readonly SpatialProjectionPlacement _placement;
    private readonly double _neutralShift;
    private readonly double _height;
    private readonly double _xDomMin;
    private readonly double _xDomMax;
    private readonly double _yDomMin;
    private readonly double _yDomMax;
    private readonly double _uMin;
    private readonly double _uMax;
    private readonly double _vMin;
    private readonly double _vMax;
    private readonly bool _periodicBoundaries;
    private readonly bool _directUvSampling;
    private readonly double _minCrossTexel;

    private double _globalBaseAllowMm = double.MaxValue;
    private double _minLookupAllowMm = double.MaxValue;
    private double[]? _cellMinAllow;

    internal TinTextureField(
        TextureField field,
        SpatialProjectionPlacement placement,
        TextureNeutral neutral,
        double height,
        double xDomMin,
        double xDomMax,
        double yDomMin,
        double yDomMax,
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        bool periodicBoundaries,
        bool directUvSampling,
        double minCrossTexel)
    {
        _field = field;
        _placement = placement;
        _neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        _height = height;
        _xDomMin = xDomMin;
        _xDomMax = xDomMax;
        _yDomMin = yDomMin;
        _yDomMax = yDomMax;
        _uMin = uMin;
        _uMax = uMax;
        _vMin = vMin;
        _vMax = vMax;
        _periodicBoundaries = periodicBoundaries;
        _directUvSampling = directUvSampling;
        _minCrossTexel = minCrossTexel;
    }

    internal TextureField Field => _field;

    internal double AbsHeight => Math.Abs(_height);

    internal double MinLookupAllowMm => _minLookupAllowMm;

    internal TinSite Sample(double x, double y, ref int sampleEvaluations)
    {
        double bndTolX = Math.Min(1e-11, 1e-4 * (_xDomMax - _xDomMin));
        double bndTolY = Math.Min(1e-11, 1e-4 * (_yDomMax - _yDomMin));
        double clampedX = Math.Clamp(x, _xDomMin, _xDomMax);
        double clampedY = Math.Clamp(y, _yDomMin, _yDomMax);
        if (Math.Abs(clampedX - _xDomMin) <= bndTolX) clampedX = _xDomMin;
        else if (Math.Abs(clampedX - _xDomMax) <= bndTolX) clampedX = _xDomMax;
        if (Math.Abs(clampedY - _yDomMin) <= bndTolY) clampedY = _yDomMin;
        else if (Math.Abs(clampedY - _yDomMax) <= bndTolY) clampedY = _yDomMax;

        double u = (clampedX + 0.5) / _field.Width;
        double v = (clampedY + 0.5) / _field.Height;
        if (clampedX == _xDomMin) u = _uMin;
        else if (clampedX == _xDomMax) u = _uMax;
        if (clampedY == _yDomMin) v = _vMin;
        else if (clampedY == _yDomMax) v = _vMax;

        (double s, double z) = SampleVertexField(u, v, ref sampleEvaluations);
        return new TinSite(clampedX, clampedY, u, v, s, z);
    }

    internal TinSite SampleBoundaryMirror(double x, double y, double u, double v, ref int sampleEvaluations)
    {
        (double s, double z) = SampleVertexField(u, v, ref sampleEvaluations);
        return new TinSite(x, y, u, v, s, z);
    }

    internal DemandMeshVertex Export(in TinSite site)
    {
        (double px, double py) = TextureGeometryMapping.TileToPhysical(_placement, site.U, site.V);
        double pz = 0.0;
        if (_height != 0.0)
        {
            if (_directUvSampling)
            {
                pz = site.Z;
            }
            else
            {
                (double pu, double pv) = TextureGeometryMapping.PhysicalToTile(_placement, px, py);
                pz = _height * (_field.SampleRepeatSmooth(pu, pv) - _neutralShift);
            }
        }

        return new DemandMeshVertex(px, py, pz, site.U, site.V);
    }

    internal bool TryCheckConstantLeaf(
        double uMin,
        double uMax,
        double vMin,
        double vMax,
        double errorAllowanceMm,
        double obs,
        out double certBound)
    {
        certBound = 0.0;
        if (uMax - uMin <= 1.0 && vMax - vMin <= 1.0)
        {
            _field.SampleRepeatRange(uMin, uMax, vMin, vMax, out double lo, out double hi);
            double constBound = Math.Abs(_height) * Math.Max(0.0, hi - lo);
            if (constBound <= Math.Min(errorAllowanceMm, 1e-12) && constBound + 1e-12 >= obs)
            {
                certBound = Math.Max(constBound, obs);
                return true;
            }
        }

        return false;
    }

    private (double S, double Z) SampleVertexField(double u, double v, ref int sampleEvaluations)
    {
        if (_height == 0.0)
        {
            return (0.0, 0.0);
        }

        double eu = u;
        double ev = v;
        if (!_periodicBoundaries && !_directUvSampling)
        {
            // Match ExportMesh/oracle round-trip coordinates so boundary-adjacent certificates stay valid across 1-ULP cell seams.
            (double px, double py) = TextureGeometryMapping.TileToPhysical(_placement, u, v);
            (eu, ev) = TextureGeometryMapping.PhysicalToTile(_placement, px, py);
        }

        double s = _field.SampleRepeatSmooth(eu, ev);
        sampleEvaluations++;
        return (s, _height * (s - _neutralShift));
    }

    internal void ConfigureLocalAllowanceLookup(
        DemandFieldIndex index,
        double absHeight,
        double globalBaseAllowMm,
        double? relativeFeatureAllowanceFraction)
    {
        _globalBaseAllowMm = Math.Max(1e-7, globalBaseAllowMm);
        _minLookupAllowMm = _globalBaseAllowMm;
        _cellMinAllow = null;

        if (relativeFeatureAllowanceFraction is not { } relFrac)
        {
            return;
        }

        ReadOnlySpan<(int X, int Y, double Variation)> extrema = index.SignificantExtrema;
        if (extrema.Length == 0 || absHeight <= 1e-15)
        {
            return;
        }

        int w = _field.Width;
        int h = _field.Height;
        double invW = 1.0 / w;
        double invH = 1.0 / h;
        double[] lookup = new double[w * h];
        Array.Fill(lookup, _globalBaseAllowMm);

        double minAllow = _globalBaseAllowMm;
        const int AmpWindowRadius = 6;
        double ampThreshold = _globalBaseAllowMm / Math.Max(1e-12, relFrac * absHeight);
        for (int i = 0; i < extrema.Length; i++)
        {
            (int ex, int ey, double variation) = extrema[i];
            if (variation >= ampThreshold)
            {
                continue;
            }

            double uMin = (ex - AmpWindowRadius + 0.5) * invW;
            double uMax = (ex + AmpWindowRadius + 0.5) * invW;
            double vMin = (ey - AmpWindowRadius + 0.5) * invH;
            double vMax = (ey + AmpWindowRadius + 0.5) * invH;
            _field.SampleRepeatRange(uMin, uMax, vMin, vMax, out double minS, out double maxS);
            if ((maxS - minS) >= ampThreshold)
            {
                continue;
            }

            double localEff = index.ComputeLocalEffectiveAllowance(
                uMin,
                uMax,
                vMin,
                vMax,
                absHeight,
                _globalBaseAllowMm,
                relFrac);
            double le = Math.Max(1e-7, Math.Min(_globalBaseAllowMm, localEff));
            if (le >= _globalBaseAllowMm)
            {
                continue;
            }

            if (le < minAllow)
            {
                minAllow = le;
            }

            int cx0 = TextureField.WrapIndex(ex - 1L, w);
            int cx1 = TextureField.WrapIndex(ex, w);
            int cy0 = TextureField.WrapIndex(ey - 1L, h) * w;
            int cy1 = TextureField.WrapIndex(ey, h) * w;
            if (le < lookup[cy0 + cx0]) lookup[cy0 + cx0] = le;
            if (le < lookup[cy0 + cx1]) lookup[cy0 + cx1] = le;
            if (le < lookup[cy1 + cx0]) lookup[cy1 + cx0] = le;
            if (le < lookup[cy1 + cx1]) lookup[cy1 + cx1] = le;
        }

        if (minAllow < _globalBaseAllowMm)
        {
            _cellMinAllow = lookup;
            _minLookupAllowMm = minAllow;
        }
    }

    internal double LocalAllowanceAtTexel(int ixWrap, int iyWrap)
    {
        if (_cellMinAllow is null)
        {
            return _globalBaseAllowMm;
        }

        int w = _field.Width;
        int h = _field.Height;
        int xPrev = ixWrap > 0 ? ixWrap - 1 : w - 1;
        int yPrev = iyWrap > 0 ? iyWrap - 1 : h - 1;
        int r0 = yPrev * w;
        int r1 = iyWrap * w;
        return Math.Min(
            Math.Min(_cellMinAllow[r0 + xPrev], _cellMinAllow[r0 + ixWrap]),
            Math.Min(_cellMinAllow[r1 + xPrev], _cellMinAllow[r1 + ixWrap]));
    }

    internal double LocalAllowanceAt(double texelX, double texelY)
    {
        if (_cellMinAllow is null)
        {
            return _globalBaseAllowMm;
        }

        int w = _field.Width;
        int h = _field.Height;
        double rx = Math.Round(texelX);
        double ry = Math.Round(texelY);
        bool onX = Math.Abs(texelX - rx) <= 1e-9;
        bool onY = Math.Abs(texelY - ry) <= 1e-9;
        if (onX && onY)
        {
            return LocalAllowanceAtTexel(TextureField.WrapIndex((long)rx, w), TextureField.WrapIndex((long)ry, h));
        }

        if (onX)
        {
            int cx0 = TextureField.WrapIndex((long)rx - 1L, w);
            int cx1 = TextureField.WrapIndex((long)rx, w);
            int cy = TextureField.WrapIndex((long)Math.Floor(texelY), h) * w;
            return Math.Min(_cellMinAllow[cy + cx0], _cellMinAllow[cy + cx1]);
        }

        if (onY)
        {
            int cx = TextureField.WrapIndex((long)Math.Floor(texelX), w);
            int cy0 = TextureField.WrapIndex((long)ry - 1L, h) * w;
            int cy1 = TextureField.WrapIndex((long)ry, h) * w;
            return Math.Min(_cellMinAllow[cy0 + cx], _cellMinAllow[cy1 + cx]);
        }

        int fx = TextureField.WrapIndex((long)Math.Floor(texelX), w);
        int fy = TextureField.WrapIndex((long)Math.Floor(texelY), h);
        return _cellMinAllow[(fy * w) + fx];
    }

    internal double MinCrossTexel => _minCrossTexel;
    internal double GlobalBaseAllowMm => _globalBaseAllowMm;
    internal bool HasLocalAllowanceLookup => _cellMinAllow is not null;

    internal TinAssessment Assess(
        in TinSite a, in TinSite b, in TinSite c, bool c0, bool c1, bool c2, double rejectRatio, ref int sampleEvaluations) =>
        TinTriangleResidualAssessor.Assess(this, a, b, c, c0, c1, c2, rejectRatio, ref sampleEvaluations);
}
