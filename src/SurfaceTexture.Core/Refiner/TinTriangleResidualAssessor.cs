using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Evaluates triangle residual bounds and support witnesses against a <see cref="TinTextureField"/>.</summary>
internal static class TinTriangleResidualAssessor
{
    internal static TinAssessment Assess(
        TinTextureField tinField, in TinSite a, in TinSite b, in TinSite c, bool c0, bool c1, bool c2, double rejectRatio, ref int sampleEvaluations)
    {
        double absHeight = tinField.AbsHeight;

        double x0 = a.X;
        double y0 = a.Y;
        double s0 = a.S;
        double x1 = b.X;
        double y1 = b.Y;
        double s1 = b.S;
        double x2 = c.X;
        double y2 = c.Y;
        double s2 = c.S;

        double area2 = ((x1 - x0) * (y2 - y0)) - ((y1 - y0) * (x2 - x0));
        double bestX = (x0 + x1 + x2) / 3.0;
        double bestY = (y0 + y1 + y2) / 3.0;
        int edgeHint = -1;
        if (area2 <= tinField.MinCrossTexel || absHeight <= 1e-15)
        {
            return new TinAssessment(0.0, 0.0, bestX, bestY, edgeHint, double.NaN);
        }

        double maxObservedMm = 0.0;
        double bestRatio = 0.0;
        double minTargetAllow = 0.96 * tinField.MinLookupAllowMm;
        int w = tinField.Field.Width;
        int h = tinField.Field.Height;
        double invW = 1.0 / w;
        double invH = 1.0 / h;
        ReadOnlySpan<double> raw = tinField.Field.SamplesSpan;

        double minY = Math.Min(y0, Math.Min(y1, y2));
        double maxY = Math.Max(y0, Math.Max(y1, y2));
        int iyStart = (int)Math.Ceiling(minY);
        int iyEnd = (int)Math.Floor(maxY);

        double invArea2 = 1.0 / area2;
        double dl0Dx = (y1 - y2) * invArea2;
        double dl1Dx = (y2 - y0) * invArea2;
        double dsDx = (dl0Dx * (s0 - s2)) + (dl1Dx * (s1 - s2));
        double c0x = x2 - x1;
        double c1x = x0 - x2;
        double dy01 = y1 - y0;
        double dy12 = y2 - y1;
        double dy20 = y0 - y2;

        int texelSamplesVisited = 0;

        for (int iy = iyStart; iy <= iyEnd; iy++)
        {
            double xL = double.PositiveInfinity;
            double xR = double.NegativeInfinity;

            if (iy >= Math.Min(y0, y1) - 1e-11 && iy <= Math.Max(y0, y1) + 1e-11)
            {
                if (Math.Abs(dy01) <= 1e-12)
                {
                    xL = Math.Min(xL, Math.Min(x0, x1));
                    xR = Math.Max(xR, Math.Max(x0, x1));
                }
                else
                {
                    double t01 = Math.Clamp((iy - y0) / dy01, 0.0, 1.0);
                    double xc = x0 + (t01 * (x1 - x0));
                    if (xc < xL) xL = xc;
                    if (xc > xR) xR = xc;
                }
            }

            if (iy >= Math.Min(y1, y2) - 1e-11 && iy <= Math.Max(y1, y2) + 1e-11)
            {
                if (Math.Abs(dy12) <= 1e-12)
                {
                    xL = Math.Min(xL, Math.Min(x1, x2));
                    xR = Math.Max(xR, Math.Max(x1, x2));
                }
                else
                {
                    double t12 = Math.Clamp((iy - y1) / dy12, 0.0, 1.0);
                    double xc = x1 + (t12 * (x2 - x1));
                    if (xc < xL) xL = xc;
                    if (xc > xR) xR = xc;
                }
            }

            if (iy >= Math.Min(y2, y0) - 1e-11 && iy <= Math.Max(y2, y0) + 1e-11)
            {
                if (Math.Abs(dy20) <= 1e-12)
                {
                    xL = Math.Min(xL, Math.Min(x2, x0));
                    xR = Math.Max(xR, Math.Max(x2, x0));
                }
                else
                {
                    double t20 = Math.Clamp((iy - y2) / dy20, 0.0, 1.0);
                    double xc = x2 + (t20 * (x0 - x2));
                    if (xc < xL) xL = xc;
                    if (xc > xR) xR = xc;
                }
            }

            if (xR < xL)
            {
                continue;
            }

            int ixStart = (int)Math.Ceiling(xL - 1e-9);
            int ixEnd = (int)Math.Floor(xR + 1e-9);
            if (ixEnd < ixStart)
            {
                continue;
            }

            int iyWrap = iy >= 0 && iy < h ? iy : (((iy % h) + h) % h);
            int rowOffset = iyWrap * w;
            double l0 = (((y1 - y2) * (ixStart - x2)) + (c0x * (iy - y2))) * invArea2;
            double l1 = (((y2 - y0) * (ixStart - x0)) + (c1x * (iy - y0))) * invArea2;
            double sLin = s2 + (l0 * (s0 - s2)) + (l1 * (s1 - s2));

            if (ixStart >= 0 && ixEnd < w)
            {
                ReadOnlySpan<double> rowSpan = raw.Slice(rowOffset, w);
                for (int ix = ixStart; ix <= ixEnd; ix++)
                {
                    double l2 = 1.0 - l0 - l1;
                    if (l0 >= -1e-7 && l1 >= -1e-7 && l2 >= -1e-7)
                    {
                        double errMm = absHeight * Math.Abs(rowSpan[ix] - sLin);
                        if (errMm > maxObservedMm)
                        {
                            maxObservedMm = errMm;
                        }

                        if (errMm > bestRatio * minTargetAllow)
                        {
                            double localAllow = !tinField.HasLocalAllowanceLookup ? tinField.GlobalBaseAllowMm : tinField.LocalAllowanceAtTexel(ix, iyWrap);
                            double ratio = errMm / (0.96 * localAllow);
                            if (ratio > bestRatio)
                            {
                                bestRatio = ratio;
                                bestX = ix;
                                bestY = iy;
                                edgeHint = -1;
                                if (ratio >= rejectRatio)
                                {
                                    return new TinAssessment(maxObservedMm, bestRatio, bestX, bestY, edgeHint, double.NaN);
                                }
                            }
                        }

                        texelSamplesVisited++;
                    }
                    l0 += dl0Dx;
                    l1 += dl1Dx;
                    sLin += dsDx;
                }
            }
            else
            {
                for (int ix = ixStart; ix <= ixEnd; ix++)
                {
                    double l2 = 1.0 - l0 - l1;
                    if (l0 >= -1e-7 && l1 >= -1e-7 && l2 >= -1e-7)
                    {
                        int ixWrap = ((ix % w) + w) % w;
                        double errMm = absHeight * Math.Abs(raw[rowOffset + ixWrap] - sLin);
                        if (errMm > maxObservedMm)
                        {
                            maxObservedMm = errMm;
                        }

                        if (errMm > bestRatio * minTargetAllow)
                        {
                            double localAllow = !tinField.HasLocalAllowanceLookup ? tinField.GlobalBaseAllowMm : tinField.LocalAllowanceAtTexel(ixWrap, iyWrap);
                            double ratio = errMm / (0.96 * localAllow);
                            if (ratio > bestRatio)
                            {
                                bestRatio = ratio;
                                bestX = ix;
                                bestY = iy;
                                edgeHint = -1;
                                if (ratio >= rejectRatio)
                                {
                                    return new TinAssessment(maxObservedMm, bestRatio, bestX, bestY, edgeHint, double.NaN);
                                }
                            }
                        }

                        texelSamplesVisited++;
                    }
                    l0 += dl0Dx;
                    l1 += dl1Dx;
                    sLin += dsDx;
                }
            }
        }

        // Short-circuit channel for barycentric probes when the caller supplied a finite rejectRatio.
        TinAssessment earlyReject = default;

        // Check edge midpoints; only probe centroid/interior/edges densely when scanline hits zero/few integer texels.
        if (texelSamplesVisited < 4)
        {
            if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0, -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject))
            {
                return earlyReject;
            }
        }
        if (texelSamplesVisited <= 8 || bestRatio <= 1.0)
        {
            if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.0, 0.5, 0.5, 0, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
            if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.5, 0.0, 0.5, 1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
            if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.5, 0.5, 0.0, 2, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
        }

        double len0 = Math.Sqrt(((x2 - x1) * (x2 - x1)) + ((y2 - y1) * (y2 - y1)));
        double len1 = Math.Sqrt(((x0 - x2) * (x0 - x2)) + ((y0 - y2) * (y0 - y2)));
        double len2 = Math.Sqrt(((x1 - x0) * (x1 - x0)) + ((y1 - y0) * (y1 - y0)));
        double maxEdge = Math.Max(len0, Math.Max(len1, len2));

        // Guard constrained perimeter edges and sub-texel sliver triangles against blind spots.
        if (area2 <= 32768.0)
        {
            if (c0 && len0 > 2.0)
            {
                int n = Math.Clamp((int)Math.Ceiling(len0 * 0.5), 2, 16);
                for (int k = 1; k < n; k++)
                {
                    double f = k / (double)n;
                    if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.0, 1.0 - f, f, 0, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                }
            }
            else if (len0 > 3.0 && texelSamplesVisited == 0)
            {
                int n = Math.Clamp((int)Math.Ceiling(len0 * 0.5), 2, 12);
                for (int k = 1; k < n; k++)
                {
                    double f = k / (double)n;
                    if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.0, 1.0 - f, f, 0, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                }
            }

            if (c1 && len1 > 2.0)
            {
                int n = Math.Clamp((int)Math.Ceiling(len1 * 0.5), 2, 16);
                for (int k = 1; k < n; k++)
                {
                    double f = k / (double)n;
                    if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, f, 0.0, 1.0 - f, 1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                }
            }
            else if (len1 > 3.0 && texelSamplesVisited == 0)
            {
                int n = Math.Clamp((int)Math.Ceiling(len1 * 0.5), 2, 12);
                for (int k = 1; k < n; k++)
                {
                    double f = k / (double)n;
                    if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, f, 0.0, 1.0 - f, 1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                }
            }

            if (c2 && len2 > 2.0)
            {
                int n = Math.Clamp((int)Math.Ceiling(len2 * 0.5), 2, 16);
                for (int k = 1; k < n; k++)
                {
                    double f = k / (double)n;
                    if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 1.0 - f, f, 0.0, 2, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                }
            }
            else if (len2 > 3.0 && texelSamplesVisited == 0)
            {
                int n = Math.Clamp((int)Math.Ceiling(len2 * 0.5), 2, 12);
                for (int k = 1; k < n; k++)
                {
                    double f = k / (double)n;
                    if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 1.0 - f, f, 0.0, 2, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                }
            }

            bool sparseBorderlineInterior = texelSamplesVisited > 0
                && texelSamplesVisited <= 4
                && bestRatio >= 0.65
                && bestRatio <= 1.0;
            if ((texelSamplesVisited == 0 || sparseBorderlineInterior) && maxEdge > 1.5)
            {
                if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.6, 0.2, 0.2, -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.2, 0.6, 0.2, -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.2, 0.2, 0.6, -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                if (texelSamplesVisited == 0 && maxEdge > 3.0)
                {
                    int n = Math.Clamp((int)Math.Ceiling(maxEdge * 0.5), 3, 12);
                    for (int k = 1; k < n; k++)
                    {
                        double f = k / (double)n;
                        if (len0 >= len1 && len0 >= len2)
                        {
                            if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.2, 0.8 * (1.0 - f), 0.8 * f, -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                        }
                        else if (len1 >= len2)
                        {
                            if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.8 * f, 0.2, 0.8 * (1.0 - f), -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                        }
                        else
                        {
                            if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.8 * (1.0 - f), 0.8 * f, 0.2, -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                        }
                    }
                }
            }

            if (bestRatio <= 1.0 && maxEdge > 0.35 && !(texelSamplesVisited == 0 && maxEdge > 3.0)
                && (texelSamplesVisited <= 12 || area2 <= 4.0 * maxEdge))
            {
                // Off-inflection & support-gated witness reachability (#1770):
                // Use the triangle's local allowance (min across vertices & centroid) rather than the global image floor
                // so one shallow feature does not trigger probe inflation across the rest of the image.
                // Regime A: Catmull-Rom S-curve inflection on sharp steps (exact step max = 0.0481*Delta; 0.08*Delta gives 1.66x safety).
                // Regime B: Equal/low-variation vertex triangles straddling a hidden narrow peak/pit via SampleRepeatRangeExact.
                // Never treat equal vertices as interior flatness, and keep CertifiedBoundMm = NaN.
                double sMin = Math.Min(s0, Math.Min(s1, s2));
                double sMax = Math.Max(s0, Math.Max(s1, s2));
                double triAllowMm = !tinField.HasLocalAllowanceLookup
                    ? tinField.GlobalBaseAllowMm
                    : Math.Min(
                        Math.Min(tinField.LocalAllowanceAt(x0, y0), tinField.LocalAllowanceAt(x1, y1)),
                        Math.Min(tinField.LocalAllowanceAt(x2, y2), tinField.LocalAllowanceAt((x0 + x1 + x2) / 3.0, (y0 + y1 + y2) / 3.0)));
                double gateMm = 0.85 * 0.96 * triAllowMm;
                double triSpanMm = absHeight * (sMax - sMin);
                bool sharpStep = 0.12 * triSpanMm > gateMm || (bestRatio >= 0.55 && texelSamplesVisited <= 8);
                bool hiddenSupportExcursion = !sharpStep && maxEdge > 1.0 && triSpanMm <= gateMm
                    && (texelSamplesVisited <= 4 || bestRatio <= 0.0)
                    && HasHiddenSupportExcursion(tinField, Math.Min(x0, Math.Min(x1, x2)), Math.Max(x0, Math.Max(x1, x2)), minY, maxY, sMin, sMax, invW, invH, absHeight, gateMm);
                if (sharpStep || hiddenSupportExcursion)
                {
                    if (!((texelSamplesVisited == 0 || sparseBorderlineInterior) && maxEdge > 1.5))
                    {
                        if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.6, 0.2, 0.2, -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                        if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.2, 0.6, 0.2, -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                        if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, 0.2, 0.2, 0.6, -1, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                    }
                    if (ProbeEdgeSupportWitnesses(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, len0, c0, 0, invW, invH, absHeight, gateMm, minTargetAllow, rejectRatio, hiddenSupportExcursion, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                    if (ProbeEdgeSupportWitnesses(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, len1, c1, 1, invW, invH, absHeight, gateMm, minTargetAllow, rejectRatio, hiddenSupportExcursion, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                    if (ProbeEdgeSupportWitnesses(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, len2, c2, 2, invW, invH, absHeight, gateMm, minTargetAllow, rejectRatio, hiddenSupportExcursion, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return earlyReject;
                }
            }
        }

        return new TinAssessment(maxObservedMm, bestRatio, bestX, bestY, edgeHint, double.NaN);
    }

    /// <summary>
    /// Runs one barycentric probe and short-circuits when <paramref name="bestRatio"/> reaches finite <paramref name="rejectRatio"/>.
    /// </summary>
    /// <returns><c>true</c> when the caller must return <paramref name="earlyReject"/>; otherwise <c>false</c>.</returns>
    private static bool ProbeBarySiteAndCheckReject(
        TinTextureField tinField,
        double x0, double y0, double s0, double x1, double y1, double s1, double x2, double y2, double s2,
        double invW, double invH, double absHeight, double minTargetAllow, double rejectRatio,
        double l0p, double l1p, double l2p, int eHint,
        ref double maxObservedMm, ref double bestRatio, ref double bestX, ref double bestY,
        ref int edgeHint, ref int sampleEvaluations, out TinAssessment earlyReject)
    {
        if (rejectRatio == double.PositiveInfinity)
        {
            ProbeBarySite(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, l0p, l1p, l2p, eHint, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations);
            earlyReject = default;
            return false;
        }

        ProbeBarySite(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, l0p, l1p, l2p, eHint, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations);
        if (bestRatio >= rejectRatio)
        {
            earlyReject = new TinAssessment(maxObservedMm, bestRatio, bestX, bestY, edgeHint, double.NaN);
            return true;
        }

        earlyReject = default;
        return false;
    }

    private static void ProbeBarySite(

        TinTextureField tinField,
        double x0, double y0, double s0, double x1, double y1, double s1, double x2, double y2, double s2,
        double invW, double invH, double absHeight, double minTargetAllow, double l0p, double l1p, double l2p, int eHint,
        ref double maxObservedMm, ref double bestRatio, ref double bestX, ref double bestY, ref int edgeHint, ref int sampleEvaluations)
    {
        double px = (l0p * x0) + (l1p * x1) + (l2p * x2);
        double py = (l0p * y0) + (l1p * y1) + (l2p * y2);
        double sExact = tinField.Field.SampleRepeatSmooth((px + 0.5) * invW, (py + 0.5) * invH);
        sampleEvaluations++;
        double sLinP = (l0p * s0) + (l1p * s1) + (l2p * s2);
        double errMm = absHeight * Math.Abs(sExact - sLinP);
        if (errMm > maxObservedMm)
        {
            maxObservedMm = errMm;
        }

        if (errMm > bestRatio * minTargetAllow)
        {
            double ratio = errMm / (0.96 * tinField.LocalAllowanceAt(px, py));
            if (ratio > bestRatio)
            {
                bestRatio = ratio;
                bestX = px;
                bestY = py;
                edgeHint = eHint;
            }
        }
    }

    private static bool HasHiddenSupportExcursion(

        TinTextureField tinField,double minX, double maxX, double minY, double maxY, double sLo, double sHi, double invW, double invH, double absHeight, double gateMm)
    {
        tinField.Field.SampleRepeatRangeExact((minX + 0.5) * invW, (maxX + 0.5) * invW, (minY + 0.5) * invH, (maxY + 0.5) * invH, out double supLo, out double supHi, out _);
        double outOfHull = Math.Max(Math.Max(0.0, supHi - sHi), Math.Max(0.0, sLo - supLo));
        return absHeight * outOfHull > gateMm;
    }

    private static bool ProbeEdgeSupportWitnesses(

        TinTextureField tinField,
        double x0, double y0, double s0, double x1, double y1, double s1, double x2, double y2, double s2,
        double len, bool constrained, int edgeIdx, double invW, double invH, double absHeight, double gateMm, double minTargetAllow, double rejectRatio,
        bool checkHiddenSupport, ref double maxObservedMm, ref double bestRatio, ref double bestX, ref double bestY, ref int edgeHint, ref int sampleEvaluations, out TinAssessment earlyReject)
    {
        earlyReject = default;
        if (len <= 0.35 || (constrained && len > 2.0)) return false;
        (double xa, double ya, double sa, double xb, double yb, double sb) = edgeIdx == 0 ? (x1, y1, s1, x2, y2, s2) : edgeIdx == 1 ? (x0, y0, s0, x2, y2, s2) : (x0, y0, s0, x1, y1, s1);
        double eLo = Math.Min(sa, sb);
        double eHi = Math.Max(sa, sb);
        bool sharpEdge = 0.08 * absHeight * (eHi - eLo) > gateMm;
        bool hiddenEdge = !sharpEdge && checkHiddenSupport && len > 1.0
            && HasHiddenSupportExcursion(tinField, Math.Min(xa, xb), Math.Max(xa, xb), Math.Min(ya, yb), Math.Max(ya, yb), eLo, eHi, invW, invH, absHeight, gateMm);
        if (!sharpEdge && !hiddenEdge) return false;
        int n = (!hiddenEdge || len <= 2.5) ? 4 : Math.Clamp((int)Math.Ceiling(len * 0.65), 4, 16);
        for (int k = 1; k < n; k++)
        {
            if (2 * k == n) continue;
            double f = k / (double)n;
            (double w0, double w1, double w2) = edgeIdx == 0 ? (0.0, 1.0 - f, f) : edgeIdx == 1 ? (1.0 - f, 0.0, f) : (1.0 - f, f, 0.0);
            if (ProbeBarySiteAndCheckReject(tinField, x0, y0, s0, x1, y1, s1, x2, y2, s2, invW, invH, absHeight, minTargetAllow, rejectRatio, w0, w1, w2, edgeIdx, ref maxObservedMm, ref bestRatio, ref bestX, ref bestY, ref edgeHint, ref sampleEvaluations, out earlyReject)) return true;
        }
        return false;
    }
}
