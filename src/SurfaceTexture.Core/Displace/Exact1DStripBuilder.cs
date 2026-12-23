using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Minimal closed-loop exact 1D strip builder for strictly axis-invariant height fields
/// (exact column invariance <c>S(x,y)=S(0,y)</c> such as P16/P17, or exact row invariance
/// <c>S(x,y)=S(x,0)</c> such as T0_sine_u). Every emitted strip triangle is certified against the
/// production clamped bicubic Catmull-Rom field via <see cref="CellBernsteinCertificate"/>;
/// non-1D fields or any uncertified segment cleanly decline and fall back to the existing reconciler.
/// </summary>
internal static class Exact1DStripBuilder
{
    private const int MaxInitialStepTransitionsPerTile = 64;
    private const int MaxAdaptiveDepth = 10;

    internal static bool TryConstructTileDomain(
        TextureField field, SpatialProjectionPlacement placement, TextureNeutral neutral,
        double height, double globalBaseAllow, double uMin, double uMax, double vMin, double vMax,
        DemandConstructionOptions options, out DemandMeshResult? result,
        out DirectionalTensorStats? directionalStats, bool requireSubChordSafety = false)
    {
        result = null;
        directionalStats = null;
        if (!TryDetectExact1DAxis(field, out bool variesAlongV))
        {
            return false;
        }

        var sw = Stopwatch.StartNew();
        int w = field.Width;
        int h = field.Height;
        int axisLen = variesAlongV ? h : w;
        double absHeight = Math.Abs(height);
        double neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;

        double cMin = (variesAlongV ? vMin : uMin) * axisLen - 0.5;
        double cMax = (variesAlongV ? vMax : uMax) * axisLen - 0.5;
        if (!double.IsFinite(cMin) || !double.IsFinite(cMax) || !(cMax > cMin))
        {
            return false;
        }

        double spanTexels = cMax - cMin;
        int maxStrips = Math.Min(options.MaxLeafRegions, options.MaxOutputTriangles / 2);
        if (maxStrips < 1 || spanTexels > maxStrips * 64.0)
        {
            return false;
        }

        // Extract 1D profile along the varying axis.
        ReadOnlySpan<double> samples = field.SamplesSpan;
        var profile = new double[axisLen];
        int transitionsPerTile = 0;
        for (int i = 0; i < axisLen; i++)
        {
            profile[i] = variesAlongV ? samples[i * w] : samples[i];
        }

        for (int i = 0; i < axisLen; i++)
        {
            if (profile[i] != profile[(i + axisLen - 1) % axisLen])
            {
                transitionsPerTile++;
            }
        }

        if (transitionsPerTile == 0)
        {
            return false;
        }

        List<double> initKnots = BuildInitialKnots(profile, axisLen, cMin, cMax, transitionsPerTile);
        if (initKnots.Count - 1 > maxStrips)
        {
            return false;
        }

        int evalCount = 0;
        double SampleAxis(double coord)
        {
            evalCount++;
            return variesAlongV
                ? field.SampleRepeatSmooth(0.5 / w, (coord + 0.5) / h)
                : field.SampleRepeatSmooth((coord + 0.5) / w, 0.5 / h);
        }

        var demandIndex = new DemandFieldIndex(field);
        double GetSegmentAllow(double a, double b)
        {
            double loUv = (a + 0.5) / axisLen, hiUv = (b + 0.5) / axisLen;
            return variesAlongV
                ? demandIndex.ComputeLocalEffectiveAllowance(uMin, uMax, Math.Max(vMin, loUv), Math.Min(vMax, hiUv), absHeight, globalBaseAllow, options.RelativeFeatureAllowanceFraction)
                : demandIndex.ComputeLocalEffectiveAllowance(Math.Max(uMin, loUv), Math.Min(uMax, hiUv), vMin, vMax, absHeight, globalBaseAllow, options.RelativeFeatureAllowanceFraction);
        }

        double stripAllow = globalBaseAllow;
        var scratch = new (long, long)[256];
        double CertifySegment(double a, double b, double sA, double sB)
        {
            long lo = (long)Math.Floor(a - 1e-12), hi = (long)Math.Floor(b + 1e-12);
            long cellSpan = (hi - lo) + 1L;
            if (cellSpan <= 0 || cellSpan * 2L > scratch.Length) return double.PositiveInfinity;

            double segAllow = GetSegmentAllow(a, b);
            double oscBound = ComputeExact1DOscillationBoundMm(profile, axisLen, a, b, sA, sB, absHeight);
            if (!double.IsFinite(oscBound) || oscBound > 0.98 * segAllow) return double.PositiveInfinity;

            int n = 0;
            double triPairBound;
            if (variesAlongV)
            {
                for (long iy = lo; iy <= hi; iy++) { scratch[n++] = (0L, iy); scratch[n++] = (1L, iy); }
                double b1 = CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(
                    field, new Vec2(0.0, a), new Vec2(1.0, a), new Vec2(1.0, b), sA, sA, sB, scratch, n, absHeight, segAllow);
                if (!double.IsFinite(b1) || b1 > segAllow) return double.PositiveInfinity;
                double b2 = CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(
                    field, new Vec2(0.0, a), new Vec2(1.0, b), new Vec2(0.0, b), sA, sB, sB, scratch, n, absHeight, segAllow);
                if (!double.IsFinite(b2) || b2 > segAllow) return double.PositiveInfinity;
                triPairBound = Math.Max(b1, b2);
            }
            else
            {
                for (long ix = lo; ix <= hi; ix++) { scratch[n++] = (ix, 0L); scratch[n++] = (ix, 1L); }
                double b1 = CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(
                    field, new Vec2(a, 0.0), new Vec2(b, 0.0), new Vec2(b, 1.0), sA, sB, sB, scratch, n, absHeight, segAllow);
                if (!double.IsFinite(b1) || b1 > segAllow) return double.PositiveInfinity;
                double b2 = CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(
                    field, new Vec2(a, 0.0), new Vec2(b, 1.0), new Vec2(a, 1.0), sA, sB, sA, scratch, n, absHeight, segAllow);
                if (!double.IsFinite(b2) || b2 > segAllow) return double.PositiveInfinity;
                triPairBound = Math.Max(b1, b2);
            }

            double combined = requireSubChordSafety ? Math.Max(oscBound, triPairBound) : triPairBound;
            return combined <= segAllow ? combined : double.PositiveInfinity;
        }

        var refinedCoords = new List<double>(initKnots.Count * 2) { initKnots[0] };
        var refinedSamples = new List<double>(initKnots.Count * 2) { SampleAxis(initKnots[0]) };
        var refinedBounds = new List<double>(initKnots.Count * 2);

        bool CertifyOrSplit(double a, double b, double sA, double sB, int depth)
        {
            if (refinedBounds.Count >= maxStrips)
            {
                return false;
            }

            double bound = CertifySegment(a, b, sA, sB);
            if (double.IsFinite(bound) && bound <= stripAllow)
            {
                refinedCoords.Add(b);
                refinedSamples.Add(sB);
                refinedBounds.Add(bound);
                return true;
            }

            if (depth >= MaxAdaptiveDepth || (b - a) <= options.MinSubTexelSpan)
            {
                return false;
            }

            double mid = 0.5 * (a + b);
            double sMid = SampleAxis(mid);
            return CertifyOrSplit(a, mid, sA, sMid, depth + 1) &&
                   CertifyOrSplit(mid, b, sMid, sB, depth + 1);
        }

        double prevCoord = initKnots[0];
        double prevSample = refinedSamples[0];
        for (int i = 1; i < initKnots.Count; i++)
        {
            double nextCoord = initKnots[i];
            double nextSample = SampleAxis(nextCoord);
            if (!CertifyOrSplit(prevCoord, nextCoord, prevSample, nextSample, 0))
            {
                return false;
            }

            prevCoord = nextCoord;
            prevSample = nextSample;
        }

        // Greedy adjacent merge for flat/co-linear consecutive segments when certified within globalBaseAllow.
        var mergedCoords = new List<double>(refinedCoords.Count) { refinedCoords[0] };
        var mergedSamples = new List<double>(refinedSamples.Count) { refinedSamples[0] };
        var mergedBounds = new List<double>(refinedBounds.Count);
        int idx = 1;
        while (idx < refinedCoords.Count)
        {
            double curStart = mergedCoords[^1];
            double curStartS = mergedSamples[^1];
            double curEnd = refinedCoords[idx];
            double curEndS = refinedSamples[idx];
            double curBound = refinedBounds[idx - 1];

            while (idx + 1 < refinedCoords.Count)
            {
                double candEnd = refinedCoords[idx + 1];
                double candEndS = refinedSamples[idx + 1];
                if ((candEnd - curStart) > 64.0)
                {
                    break;
                }

                double mergedBound = CertifySegment(curStart, candEnd, curStartS, candEndS);
                if (!double.IsFinite(mergedBound) || mergedBound > stripAllow)
                {
                    break;
                }

                curEnd = candEnd;
                curEndS = candEndS;
                curBound = mergedBound;
                idx++;
            }

            mergedCoords.Add(curEnd);
            mergedSamples.Add(curEndS);
            mergedBounds.Add(curBound);
            idx++;
        }

        int stripCount = mergedBounds.Count;
        var vertices = new List<DemandMeshVertex>((stripCount + 1) * 2);
        var triangles = new List<DemandMeshTriangle>(stripCount * 2);
        var regions = new List<TextureDemandRegion>(stripCount);
        double maxCert = 0.0;
        double maxObs = 0.0;
        int constantRegions = 0;

        for (int i = 0; i <= stripCount; i++)
        {
            double uA, vA, uB, vB;
            if (variesAlongV)
            {
                double v = i == 0 ? vMin : (i == stripCount ? vMax : (mergedCoords[i] + 0.5) / h);
                uA = uMin; vA = v;
                uB = uMax; vB = v;
            }
            else
            {
                double u = i == 0 ? uMin : (i == stripCount ? uMax : (mergedCoords[i] + 0.5) / w);
                uA = u; vA = vMin;
                uB = u; vB = vMax;
            }

            double z = height * (mergedSamples[i] - neutralShift);
            (double xA, double yA) = TextureGeometryMapping.TileToPhysical(placement, uA, vA);
            (double xB, double yB) = TextureGeometryMapping.TileToPhysical(placement, uB, vB);
            vertices.Add(new DemandMeshVertex(xA, yA, z, uA, vA));
            vertices.Add(new DemandMeshVertex(xB, yB, z, uB, vB));
        }

        for (int i = 0; i < stripCount; i++)
        {
            int v00 = i * 2;
            int v10 = v00 + 1;
            int v01 = v00 + 2;
            int v11 = v00 + 3;

            int triStart = triangles.Count;
            if (variesAlongV)
            {
                triangles.Add(new DemandMeshTriangle(v00, v10, v11));
                triangles.Add(new DemandMeshTriangle(v00, v11, v01));
            }
            else
            {
                triangles.Add(new DemandMeshTriangle(v00, v01, v11));
                triangles.Add(new DemandMeshTriangle(v00, v11, v10));
            }

            double a = mergedCoords[i];
            double b = mergedCoords[i + 1];
            double sA = mergedSamples[i];
            double sB = mergedSamples[i + 1];
            double obs = 0.0;
            if (height != 0.0)
            {
                for (int k = 1; k <= 3; k++)
                {
                    double t = k * 0.25;
                    double sTrue = SampleAxis(a + (t * (b - a)));
                    double sLin = sA + (t * (sB - sA));
                    double err = absHeight * Math.Abs(sTrue - sLin);
                    if (err > obs) obs = err;
                }

                for (int ti = triStart; ti < triangles.Count; ti++)
                {
                    double triObs = MeasureTriangleBarycentricErrorMm(field, height, neutralShift, vertices, triangles[ti], ref evalCount);
                    if (triObs > obs) obs = triObs;
                }
            }

            double segAllowEmit = GetSegmentAllow(a, b);
            double cert = mergedBounds[i];
            if (!double.IsFinite(cert) || cert > segAllowEmit || obs > cert + 1e-12)
            {
                return false;
            }

            if (cert > maxCert) maxCert = cert;
            if (obs > maxObs) maxObs = obs;

            TextureDemandKind kind = cert <= 1e-12 ? TextureDemandKind.Constant : TextureDemandKind.LocalPolynomial;
            if (kind == TextureDemandKind.Constant) constantRegions++;

            double rUMin = variesAlongV ? uMin : vertices[v00].U;
            double rUMax = variesAlongV ? uMax : vertices[v01].U;
            double rVMin = variesAlongV ? vertices[v00].V : vMin;
            double rVMax = variesAlongV ? vertices[v01].V : vMax;
            regions.Add(new TextureDemandRegion(rUMin, rUMax, rVMin, rVMax, kind, cert, obs, 0.0));
        }

        sw.Stop();
        var metrics = new DemandMeshMetrics(
            InitialCellCount: stripCount,
            MergedRegionCount: stripCount,
            ConstantRegionCount: constantRegions,
            AffineRegionCount: 0,
            LocalPolynomialRegionCount: stripCount - constantRegions,
            UncertifiedRegionCount: 0,
            FinalVertexCount: vertices.Count,
            FinalTriangleCount: triangles.Count,
            InteriorTextureSitesOnCertifiedRegions: 0,
            PyramidQueries: 0,
            AffineResidualChecks: 0,
            MaxTexelsScanned: 0,
            TotalHaloTexelsScanned: 0,
            TextureSampleEvaluations: evalCount,
            ResidualRefinementOps: 0,
            MaxCertifiedBoundMm: maxCert,
            MaxObservedResidualMm: maxObs,
            MaxUnresolvedDemandMm: 0.0,
            AnalysisElapsedMs: 0.0,
            MergeElapsedMs: 0.0,
            ConstructionElapsedMs: sw.Elapsed.TotalMilliseconds,
            TotalElapsedMs: sw.Elapsed.TotalMilliseconds);

        result = new DemandMeshResult(regions, vertices, triangles, metrics);
        directionalStats = new DirectionalTensorStats(
            MeanCoherence: 1.0,
            BlockCoherence: 1.0,
            DominantAngleDegrees: variesAlongV ? 0.0 : 90.0,
            MeanAnisotropyRatio: 1.0,
            DirectionalBlockCount: 1,
            IsotropicFallbackBlockCount: 0,
            ContourPolylineCount: stripCount + 1,
            MeanTriangleAspectRatio: 1.0);
        return true;
    }

    internal static double MeasureTriangleBarycentricErrorMm(
        TextureField field, double height, double neutralShift,
        IReadOnlyList<DemandMeshVertex> vertices, DemandMeshTriangle tri, ref int evalCount)
    {
        DemandMeshVertex va = vertices[tri.A];
        DemandMeshVertex vb = vertices[tri.B];
        DemandMeshVertex vc = vertices[tri.C];
        double maxErr = 0.0;
        ReadOnlySpan<double> w0 = stackalloc double[] { 1.0 / 3.0, 0.5, 0.25, 0.25 };
        ReadOnlySpan<double> w1 = stackalloc double[] { 1.0 / 3.0, 0.25, 0.5, 0.25 };
        ReadOnlySpan<double> w2 = stackalloc double[] { 1.0 / 3.0, 0.25, 0.25, 0.5 };
        for (int p = 0; p < 4; p++)
        {
            double l0 = w0[p], l1 = w1[p], l2 = w2[p];
            double u = (l0 * va.U) + (l1 * vb.U) + (l2 * vc.U);
            double v = (l0 * va.V) + (l1 * vb.V) + (l2 * vc.V);
            double zLin = (l0 * va.Z) + (l1 * vb.Z) + (l2 * vc.Z);
            double zTrue = height * (field.SampleRepeatSmooth(u, v) - neutralShift);
            evalCount++;
            double err = Math.Abs(zTrue - zLin);
            if (err > maxErr) maxErr = err;
        }

        return maxErr;
    }

    internal static bool TryDetectExact1DAxis(TextureField field, out bool variesAlongV)
    {
        variesAlongV = false;
        int w = field.Width;
        int h = field.Height;
        if (w <= 1 && h <= 1)
        {
            return false;
        }

        ReadOnlySpan<double> samples = field.SamplesSpan;
        bool constAlongX = w > 1;
        if (constAlongX)
        {
            for (int y = 0; y < h && constAlongX; y++)
            {
                int row = y * w;
                double first = samples[row];
                for (int x = 1; x < w; x++)
                {
                    if (samples[row + x] != first)
                    {
                        constAlongX = false;
                        break;
                    }
                }
            }
        }

        bool constAlongY = h > 1;
        if (constAlongY)
        {
            for (int y = 1; y < h && constAlongY; y++)
            {
                int row = y * w;
                for (int x = 0; x < w; x++)
                {
                    if (samples[row + x] != samples[x])
                    {
                        constAlongY = false;
                        break;
                    }
                }
            }
        }

        if (constAlongX == constAlongY)
        {
            return false;
        }

        variesAlongV = constAlongX;
        return true;
    }

    private static List<double> BuildInitialKnots(
        double[] profile,
        int axisLen,
        double cMin,
        double cMax,
        int transitionsPerTile)
    {
        if (transitionsPerTile > MaxInitialStepTransitionsPerTile)
        {
            int count = Math.Clamp((int)Math.Ceiling((cMax - cMin) / 8.0), 8, 512);
            var smooth = new List<double>(count + 1);
            for (int i = 0; i <= count; i++)
            {
                smooth.Add(i == count ? cMax : cMin + ((cMax - cMin) * (i / (double)count)));
            }

            return smooth;
        }

        var knotSet = new SortedSet<double> { cMin, cMax };
        long startIdx = (long)Math.Floor(cMin) - 2L;
        long endIdx = (long)Math.Ceiling(cMax) + 2L;
        for (long i = startIdx; i <= endIdx; i++)
        {
            int cur = WrapLong(i, axisLen);
            int prev = WrapLong(i - 1L, axisLen);
            if (profile[cur] != profile[prev])
            {
                for (int offset = -2; offset <= 1; offset++)
                {
                    double k = i + offset;
                    if (k > cMin + 1e-9 && k < cMax - 1e-9)
                    {
                        knotSet.Add(k);
                    }
                }
            }
        }

        return new List<double>(knotSet);
    }

    private static double ComputeExact1DOscillationBoundMm(
        double[] profile, int axisLen, double a, double b, double sA, double sB, double absHeight)
    {
        double span = b - a;
        if (!double.IsFinite(span) || span <= 1e-15)
        {
            return 0.0;
        }

        double slope = (sB - sA) / span;
        long loCell = (long)Math.Floor(a);
        long hiCell = (long)Math.Floor(b);
        double maxPos = 0.0;
        double minNeg = 0.0;

        for (long k = loCell; k <= hiCell; k++)
        {
            double t0 = Math.Clamp(a - k, 0.0, 1.0);
            double t1 = Math.Clamp(b - k, 0.0, 1.0);
            if (t1 - t0 <= 1e-15)
            {
                continue;
            }

            double p0 = profile[WrapLong(k - 1L, axisLen)];
            double p1 = profile[WrapLong(k, axisLen)];
            double p2 = profile[WrapLong(k + 1L, axisLen)];
            double p3 = profile[WrapLong(k + 2L, axisLen)];
            double lo = Math.Min(p1, p2);
            double hi = Math.Max(p1, p2);

            double c0 = p1;
            double c1 = p1 + ((p2 - p0) / 6.0);
            double c2 = p2 - ((p3 - p1) / 6.0);
            double c3 = p2;

            // Restrict cubic Bezier from [0, 1] to [t0, 1] via de Casteljau.
            double q01 = c0 + (t0 * (c1 - c0));
            double q12 = c1 + (t0 * (c2 - c1));
            double q23 = c2 + (t0 * (c3 - c2));
            double q012 = q01 + (t0 * (q12 - q01));
            double q123 = q12 + (t0 * (q23 - q12));
            double r0 = q012 + (t0 * (q123 - q012));
            double r1 = q123;
            double r2 = q23;
            double r3 = c3;

            // Restrict from [t0, 1] to [t0, t1].
            double u = (1.0 - t0) > 1e-15 ? Math.Clamp((t1 - t0) / (1.0 - t0), 0.0, 1.0) : 1.0;
            double u01 = r0 + (u * (r1 - r0));
            double u12 = r1 + (u * (r2 - r1));
            double u23 = r2 + (u * (r3 - r2));
            double u012 = u01 + (u * (u12 - u01));
            double u123 = u12 + (u * (u23 - u12));
            double d0 = r0;
            double d1 = u01;
            double d2 = u012;
            double d3 = u012 + (u * (u123 - u012));

            double off0 = (k + t0) - a;
            double off1 = (k + t1) - a;
            double maxOff = Math.Max(Math.Abs(off0), Math.Abs(off1)) + (Math.Abs((double)k) * 0.0625) + 1.0;
            double epsLin = 32e-15 * (Math.Abs(sA) + (Math.Abs(slope) * maxOff));
            double lA = sA + (slope * off0);
            double lB = sA + (slope * off1);
            double l0 = lA;
            double l1 = ((2.0 * lA) + lB) / 3.0;
            double l2 = (lA + (2.0 * lB)) / 3.0;
            double l3 = lB;
            double lMin = Math.Min(lA, lB) - epsLin;
            double lMax = Math.Max(lA, lB) + epsLin;

            double epsFp = 256e-15 * Math.Max(1.0, Math.Max(Math.Abs(lo), Math.Abs(hi)));
            double posRaw = Math.Max(
                Math.Max(Math.Max(lo, d0) - l0, Math.Max(lo, d1) - l1),
                Math.Max(Math.Max(lo, d2) - l2, Math.Max(lo, d3) - l3));
            double negRaw = Math.Min(
                Math.Min(Math.Min(hi, d0) - l0, Math.Min(hi, d1) - l1),
                Math.Min(Math.Min(hi, d2) - l2, Math.Min(hi, d3) - l3));

            double cellPos = Math.Min(hi - lMin, posRaw + epsLin) + epsFp;
            double cellNeg = Math.Max(lo - lMax, negRaw - epsLin) - epsFp;
            if (cellPos > maxPos) maxPos = cellPos;
            if (cellNeg < minNeg) minNeg = cellNeg;
        }

        return absHeight * (maxPos - minNeg);
    }

    private static int WrapLong(long index, int length)
    {
        long r = index % length;
        return (int)(r < 0 ? r + length : r);
    }
}
