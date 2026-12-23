using System;
using System.Collections.Generic;
using System.Diagnostics;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Non-propagating exact rectilinear band + crossing-node mesh builder for strictly separable
/// 2D grid textures satisfying <c>A(x,y) = p(x) + q(y) - p(x)*q(y)</c> (e.g. P07) or its dual
/// <c>A(x,y) = p(x)*q(y)</c> (e.g. inverted P07) with exact zero separability residual.
/// Keeps flat corridors and troughs at 1 interval, fans verified constant sub-blocks (including shared
/// internal band edges) with zero interior vertices, enforces region-local allowance and actual emitted
/// vertex lifts, and certifies every emitted triangle via <see cref="CellBernsteinCertificate"/>.
/// </summary>
internal static class Exact2DRectilinearGridBuilder
{
    private const int MaxTransitionsPerAxis = 128;
    private const int MaxStepSubdivisions = 8;
    private const int MaxShoulderSubdivisions = 3;

    private enum BandKind : byte { Constant = 0, Shoulder = 1, Step = 2 }

    private readonly record struct AxisBand(double Start, double End, BandKind Kind, long CellIndex, long EndCellIndex);

    private readonly record struct StencilKey(
        long P0, long P1, long P2, long P3, long P4,
        long Q0, long Q1, long Q2, long Q3, long Q4,
        long U0, long U1, long V0, long V1, long AllowBits,
        byte SubX, byte SubY, bool AllowStar);

    private readonly record struct CellPlan(
        bool Certified, bool IsFlatBlock, double MaxBoundMm, byte[] SubQuadModes, int ExtraCenterVerts, int TriangleCount);

    internal static bool TryConstructTileDomain(
        TextureField field, SpatialProjectionPlacement placement, TextureNeutral neutral,
        double height, double globalBaseAllow, double uMin, double uMax, double vMin, double vMax,
        DemandConstructionOptions options, bool requireSubChordSafety, out DemandMeshResult? result)
    {
        result = null;
        if (!TryDetectSeparableProfiles(field, out double[] p, out double[] q, out bool isAdditiveOr)) return false;

        var sw = Stopwatch.StartNew();
        int w = field.Width, h = field.Height;
        double absHeight = Math.Abs(height), neutralShift = neutral == TextureNeutral.MidGray ? 0.5 : 0.0;
        double cMinX = (uMin * w) - 0.5, cMaxX = (uMax * w) - 0.5;
        double cMinY = (vMin * h) - 0.5, cMaxY = (vMax * h) - 0.5;
        if (!double.IsFinite(cMinX) || !double.IsFinite(cMaxX) || !(cMaxX > cMinX) ||
            !double.IsFinite(cMinY) || !double.IsFinite(cMaxY) || !(cMaxY > cMinY))
            return false;

        List<AxisBand> xBands = BuildAxisBands(p, w, cMinX, cMaxX, isAdditiveOr);
        List<AxisBand> yBands = BuildAxisBands(q, h, cMinY, cMaxY, isAdditiveOr);
        if (xBands.Count == 0 || yBands.Count == 0) return false;

        long coarseBlockCount = (long)xBands.Count * yBands.Count;
        if (coarseBlockCount > options.MaxLeafRegions || coarseBlockCount * 2L > options.MaxOutputTriangles)
            return false;

        var demandIndex = new DemandFieldIndex(field);
        var blockFlat = new bool[xBands.Count, yBands.Count];
        var blockEdgeExactFlat = new bool[xBands.Count, yBands.Count];
        var blockLocalAllow = new double[xBands.Count, yBands.Count];
        for (int by = 0; by < yBands.Count; by++)
        {
            AxisBand yb = yBands[by];
            double bVMin = by == 0 ? vMin : (yb.Start + 0.5) / h;
            double bVMax = by == yBands.Count - 1 ? vMax : (yb.End + 0.5) / h;
            for (int bx = 0; bx < xBands.Count; bx++)
            {
                AxisBand xb = xBands[bx];
                if (!VerifyBlockSupportConsistency(field, xb, yb, out bool isFlat, out bool edgeExactFlat)) return false;
                blockFlat[bx, by] = isFlat;
                blockEdgeExactFlat[bx, by] = edgeExactFlat;
                double bUMin = bx == 0 ? uMin : (xb.Start + 0.5) / w;
                double bUMax = bx == xBands.Count - 1 ? uMax : (xb.End + 0.5) / w;
                blockLocalAllow[bx, by] = demandIndex.ComputeLocalEffectiveAllowance(
                    bUMin, bUMax, bVMin, bVMax, absHeight, globalBaseAllow, options.RelativeFeatureAllowanceFraction);
            }
        }

        double triFactor = requireSubChordSafety ? 0.48 : 0.98;
        var planCache = new Dictionary<StencilKey, CellPlan>(64);
        int evalCount = 0, chosenStepSub = -1, chosenShoulderSub = -1;
        CellPlan[,]? chosenPlans = null;
        long chosenTotalTris = long.MaxValue;

        for (int shoulderSub = 1; shoulderSub <= MaxShoulderSubdivisions; shoulderSub++)
        {
            for (int stepSub = 1; stepSub <= MaxStepSubdivisions; stepSub++)
            {
                int cap = chosenPlans is not null ? (int)Math.Min(options.MaxOutputTriangles, chosenTotalTris - 1) : options.MaxOutputTriangles;
                if (cap > 0 && TryCertifyBandGrid(
                        field, p, q, xBands, yBands, blockFlat, blockLocalAllow, triFactor,
                        stepSub, shoulderSub, absHeight, cap, planCache, ref evalCount,
                        out CellPlan[,]? plans, out long totalTris) &&
                    totalTris < chosenTotalTris)
                {
                    chosenStepSub = stepSub; chosenShoulderSub = shoulderSub;
                    chosenPlans = plans; chosenTotalTris = totalTris;
                    break;
                }
            }
        }

        if (chosenStepSub < 0 || chosenPlans is null || chosenTotalTris <= 0 || chosenTotalTris > options.MaxOutputTriangles)
            return false;

        BuildAxisCoordinates(xBands, chosenStepSub, chosenShoulderSub, out double[] xCoords, out int[] xBandStartIdx, out int[] xBandSubs);
        BuildAxisCoordinates(yBands, chosenStepSub, chosenShoulderSub, out double[] yCoords, out int[] yBandStartIdx, out int[] yBandSubs);

        int nx = xCoords.Length, ny = yCoords.Length;
        var gridVertIdx = new int[nx * ny];
        Array.Fill(gridVertIdx, -1);
        var vertices = new List<DemandMeshVertex>(Math.Min((nx * ny) + 1024, (int)chosenTotalTris + 16));

        int GetOrAddGridVert(int ix, int iy)
        {
            int slot = (iy * nx) + ix;
            int existing = gridVertIdx[slot];
            if (existing >= 0) return existing;
            double u = ix == 0 ? uMin : (ix == nx - 1 ? uMax : (xCoords[ix] + 0.5) / w);
            double v = iy == 0 ? vMin : (iy == ny - 1 ? vMax : (yCoords[iy] + 0.5) / h);
            double s = field.SampleRepeatSmooth(u, v);
            evalCount++;
            (double px, double py) = TextureGeometryMapping.TileToPhysical(placement, u, v);
            int idx = vertices.Count;
            vertices.Add(new DemandMeshVertex(px, py, height * (s - neutralShift), u, v));
            gridVertIdx[slot] = idx;
            return idx;
        }

        var triangles = new List<DemandMeshTriangle>((int)chosenTotalTris);
        var regions = new List<TextureDemandRegion>((int)coarseBlockCount);
        ReadOnlySpan<double> rawSamples = field.SamplesSpan;
        double maxCert = 0.0, maxObs = 0.0;
        int constantRegions = 0, extraCenters = 0;

        for (int by = 0; by < yBands.Count; by++)
        {
            AxisBand yb = yBands[by];
            int sy0 = yBandStartIdx[by], subY = yBandSubs[by];
            double rVMin = sy0 == 0 ? vMin : (yCoords[sy0] + 0.5) / h;
            double rVMax = (sy0 + subY) == ny - 1 ? vMax : (yCoords[sy0 + subY] + 0.5) / h;

            for (int bx = 0; bx < xBands.Count; bx++)
            {
                AxisBand xb = xBands[bx];
                int sx0 = xBandStartIdx[bx], subX = xBandSubs[bx];
                double rUMin = sx0 == 0 ? uMin : (xCoords[sx0] + 0.5) / w;
                double rUMax = (sx0 + subX) == nx - 1 ? uMax : (xCoords[sx0 + subX] + 0.5) / w;
                CellPlan plan = chosenPlans[bx, by];
                int blockTriStart = triangles.Count;

                if (plan.IsFlatBlock)
                {
                    int vOrigin = GetOrAddGridVert(sx0, sy0), vBR = GetOrAddGridVert(sx0 + subX, sy0);
                    int vTR = GetOrAddGridVert(sx0 + subX, sy0 + subY), vTL = GetOrAddGridVert(sx0, sy0 + subY);
                    if (subX == 1 && subY == 1)
                    { triangles.Add(new DemandMeshTriangle(vOrigin, vBR, vTR)); triangles.Add(new DemandMeshTriangle(vOrigin, vTR, vTL)); }
                    else EmitFlatBlockConformalFan(sx0, sy0, subX, subY, GetOrAddGridVert, triangles);
                }
                else
                {
                    for (int qy = 0; qy < subY; qy++)
                    {
                        int gy0 = sy0 + qy, gy1 = gy0 + 1;
                        for (int qx = 0; qx < subX; qx++)
                        {
                            int gx0 = sx0 + qx, gx1 = gx0 + 1;
                            int v00 = GetOrAddGridVert(gx0, gy0), v10 = GetOrAddGridVert(gx1, gy0);
                            int v01 = GetOrAddGridVert(gx0, gy1), v11 = GetOrAddGridVert(gx1, gy1);
                            byte mode = plan.SubQuadModes[(qy * subX) + qx];
                            if (mode == 0)
                            { triangles.Add(new DemandMeshTriangle(v00, v10, v11)); triangles.Add(new DemandMeshTriangle(v00, v11, v01)); }
                            else if (mode == 1)
                            { triangles.Add(new DemandMeshTriangle(v00, v10, v01)); triangles.Add(new DemandMeshTriangle(v10, v11, v01)); }
                            else
                            {
                                double uMid = 0.5 * (vertices[v00].U + vertices[v11].U), vMid = 0.5 * (vertices[v00].V + vertices[v11].V);
                                double sMid = field.SampleRepeatSmooth(uMid, vMid); evalCount++;
                                (double cx, double cy) = TextureGeometryMapping.TileToPhysical(placement, uMid, vMid);
                                int vc = vertices.Count;
                                vertices.Add(new DemandMeshVertex(cx, cy, height * (sMid - neutralShift), uMid, vMid)); extraCenters++;
                                triangles.Add(new DemandMeshTriangle(v00, v10, vc)); triangles.Add(new DemandMeshTriangle(v10, v11, vc));
                                triangles.Add(new DemandMeshTriangle(v11, v01, vc)); triangles.Add(new DemandMeshTriangle(v01, v00, vc));
                            }
                        }
                    }
                }

                double rawBound = plan.MaxBoundMm;
                if (height != 0.0)
                {
                    if (plan.IsFlatBlock)
                    {
                        double zRef = height * (rawSamples[(WrapLong(yb.CellIndex, h) * w) + WrapLong(xb.CellIndex, w)] - neutralShift);
                        double maxLiftDiff = 0.0;
                        for (int ti = blockTriStart; ti < triangles.Count; ti++)
                        {
                            DemandMeshTriangle tri = triangles[ti];
                            maxLiftDiff = Math.Max(maxLiftDiff, Math.Abs(vertices[tri.A].Z - zRef));
                            maxLiftDiff = Math.Max(maxLiftDiff, Math.Abs(vertices[tri.B].Z - zRef));
                            maxLiftDiff = Math.Max(maxLiftDiff, Math.Abs(vertices[tri.C].Z - zRef));
                        }

                        if (!blockEdgeExactFlat[bx, by] || maxLiftDiff > 0.0)
                            rawBound = Math.Max(rawBound, maxLiftDiff + (absHeight * 512e-15));
                    }
                    else if (xb.CellIndex != xb.EndCellIndex || yb.CellIndex != yb.EndCellIndex ||
                             bx == 0 || bx == xBands.Count - 1 || by == 0 || by == yBands.Count - 1)
                    {
                        rawBound += absHeight * 64e-15 * Math.Max(1.0, Math.Max(xb.End - xb.Start, yb.End - yb.Start));
                    }
                }

                double cert = requireSubChordSafety ? 2.0 * rawBound : rawBound;
                double blockObs = 0.0;
                if (height != 0.0)
                {
                    for (int ti = blockTriStart; ti < triangles.Count; ti++)
                    {
                        double triObs = Exact1DStripBuilder.MeasureTriangleBarycentricErrorMm(
                            field, height, neutralShift, vertices, triangles[ti], ref evalCount);
                        if (triObs > blockObs) blockObs = triObs;
                    }
                }

                if (!double.IsFinite(cert) || cert > blockLocalAllow[bx, by] || blockObs > cert + 1e-12)
                    return false;

                if (cert > maxCert) maxCert = cert;
                if (blockObs > maxObs) maxObs = blockObs;
                TextureDemandKind kind = cert <= 1e-12 ? TextureDemandKind.Constant : TextureDemandKind.LocalPolynomial;
                if (kind == TextureDemandKind.Constant) constantRegions++;
                regions.Add(new TextureDemandRegion(rUMin, rUMax, rVMin, rVMax, kind, cert, blockObs, 0.0));
            }
        }

        sw.Stop();
        var metrics = new DemandMeshMetrics(
            (int)coarseBlockCount, regions.Count, constantRegions, 0, regions.Count - constantRegions, 0,
            vertices.Count, triangles.Count, extraCenters, 0, 0, 0, 0, evalCount, 0,
            maxCert, maxObs, 0.0, 0.0, 0.0, sw.Elapsed.TotalMilliseconds, sw.Elapsed.TotalMilliseconds);
        result = new DemandMeshResult(regions, vertices, triangles, metrics);
        return true;
    }

    private static void EmitFlatBlockConformalFan(
        int sx0, int sy0, int subX, int subY, Func<int, int, int> getVert, List<DemandMeshTriangle> triangles)
    {
        int vL1 = getVert(sx0, sy0 + 1), vBR = getVert(sx0 + subX, sy0), vTLast = getVert(sx0 + subX - 1, sy0 + subY);
        for (int i = 0; i < subX; i++) triangles.Add(new DemandMeshTriangle(getVert(sx0 + i, sy0), getVert(sx0 + i + 1, sy0), vL1));
        for (int j = 1; j < subY; j++) triangles.Add(new DemandMeshTriangle(vBR, getVert(sx0, sy0 + j + 1), getVert(sx0, sy0 + j)));
        for (int i = 0; i < subX - 1; i++) triangles.Add(new DemandMeshTriangle(vBR, getVert(sx0 + i + 1, sy0 + subY), getVert(sx0 + i, sy0 + subY)));
        for (int j = 0; j < subY; j++) triangles.Add(new DemandMeshTriangle(getVert(sx0 + subX, sy0 + j), getVert(sx0 + subX, sy0 + j + 1), vTLast));
    }

    internal static bool TryDetectSeparableProfiles(
        TextureField field, out double[] p, out double[] q, out bool isAdditiveOr)
    {
        p = Array.Empty<double>(); q = Array.Empty<double>(); isAdditiveOr = true;
        int w = field.Width, h = field.Height;
        if (w < 2 || h < 2) return false;

        ReadOnlySpan<double> samples = field.SamplesSpan;
        var pMin = new double[w]; var pMax = new double[w];
        var qMin = new double[h]; var qMax = new double[h];
        Array.Fill(pMin, double.PositiveInfinity); Array.Fill(pMax, double.NegativeInfinity);
        Array.Fill(qMin, double.PositiveInfinity); Array.Fill(qMax, double.NegativeInfinity);

        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            double rMin = double.PositiveInfinity, rMax = double.NegativeInfinity;
            for (int x = 0; x < w; x++)
            {
                double v = samples[row + x];
                if (!double.IsFinite(v)) return false;
                if (v < rMin) rMin = v; if (v > rMax) rMax = v;
                if (v < pMin[x]) pMin[x] = v; if (v > pMax[x]) pMax[x] = v;
            }
            qMin[y] = rMin; qMax[y] = rMax;
        }

        if (HasBoundedNonConstantTransitions(pMin) && HasBoundedNonConstantTransitions(qMin))
        {
            bool okOr = true;
            for (int y = 0; y < h && okOr; y++)
            {
                int row = y * w; double qy = qMin[y];
                for (int x = 0; x < w; x++)
                {
                    double px = pMin[x];
                    double expOr = px == 0.0 ? qy : (qy == 0.0 ? px : ((px == 1.0 || qy == 1.0) ? 1.0 : (px + qy - (px * qy))));
                    if (samples[row + x] != expOr) { okOr = false; break; }
                }
            }
            if (okOr) { p = pMin; q = qMin; isAdditiveOr = true; return true; }
        }

        if (HasBoundedNonConstantTransitions(pMax) && HasBoundedNonConstantTransitions(qMax))
        {
            bool okAnd = true;
            for (int y = 0; y < h && okAnd; y++)
            {
                int row = y * w; double qy = qMax[y];
                for (int x = 0; x < w; x++)
                {
                    double px = pMax[x];
                    double expAnd = (px == 0.0 || qy == 0.0) ? 0.0 : (px == 1.0 ? qy : (qy == 1.0 ? px : (px * qy)));
                    if (samples[row + x] != expAnd) { okAnd = false; break; }
                }
            }
            if (okAnd) { p = pMax; q = qMax; isAdditiveOr = false; return true; }
        }

        return false;
    }

    private static bool HasBoundedNonConstantTransitions(double[] prof)
    {
        int len = prof.Length, transitions = 0;
        double lo = prof[0], hi = prof[0];
        for (int i = 0; i < len; i++)
        { double v = prof[i]; if (v < lo) lo = v; if (v > hi) hi = v; if (v != prof[(i + len - 1) % len]) transitions++; }
        return hi > lo && transitions > 0 && transitions <= MaxTransitionsPerAxis;
    }

    private static List<AxisBand> BuildAxisBands(double[] prof, int len, double cMin, double cMax, bool isAdditiveOr)
    {
        var bands = new List<AxisBand>();
        long kStart = (long)Math.Floor(cMin), kEnd = (long)Math.Floor(cMax);
        double absorbing = isAdditiveOr ? 1.0 : 0.0;
        for (long k = kStart; k <= kEnd; k++)
        {
            double a = Math.Max(cMin, k), b = Math.Min(cMax, k + 1.0);
            if (b - a <= 1e-12) continue;
            double p0 = prof[WrapLong(k - 1L, len)], p1 = prof[WrapLong(k, len)];
            double p2 = prof[WrapLong(k + 1L, len)], p3 = prof[WrapLong(k + 2L, len)];
            BandKind kind = p1 != p2
                ? BandKind.Step
                : ((p0 == p1 && p2 == p3) || (p1 == absorbing && p2 == absorbing) ? BandKind.Constant : BandKind.Shoulder);
            if (kind == BandKind.Constant && bands.Count > 0 && bands[^1].Kind == BandKind.Constant)
                bands[^1] = bands[^1] with { End = b, EndCellIndex = k };
            else
                bands.Add(new AxisBand(a, b, kind, k, k));
        }

        return bands;
    }

    private static bool TryCertifyBandGrid(
        TextureField field, double[] p, double[] q, List<AxisBand> xBands, List<AxisBand> yBands,
        bool[,] blockFlat, double[,] blockLocalAllow, double triFactor,
        int stepSub, int shoulderSub, double absHeight, int maxOutputTris,
        Dictionary<StencilKey, CellPlan> planCache, ref int evalCount,
        out CellPlan[,]? plans, out long totalTris)
    {
        plans = new CellPlan[xBands.Count, yBands.Count];
        totalTris = 0;
        int w = field.Width, h = field.Height;
        var scratch = new (long, long)[4];

        for (int by = 0; by < yBands.Count; by++)
        {
            AxisBand yb = yBands[by];
            byte subY = yb.Kind == BandKind.Constant ? (byte)1 : (byte)(yb.Kind == BandKind.Step ? stepSub : shoulderSub);
            long iy = yb.CellIndex;
            double q0 = q[WrapLong(iy - 1L, h)], q1 = q[WrapLong(iy, h)], q2 = q[WrapLong(iy + 1L, h)];
            double q3 = q[WrapLong(iy + 2L, h)], q4 = q[WrapLong(iy + 3L, h)];
            double v0 = yb.Kind == BandKind.Constant ? 0.0 : yb.Start - iy;
            double v1 = yb.Kind == BandKind.Constant ? 1.0 : yb.End - iy;

            for (int bx = 0; bx < xBands.Count; bx++)
            {
                AxisBand xb = xBands[bx];
                byte subX = xb.Kind == BandKind.Constant ? (byte)1 : (byte)(xb.Kind == BandKind.Step ? stepSub : shoulderSub);
                CellPlan plan;
                if (blockFlat[bx, by]) plan = new CellPlan(true, true, 0.0, Array.Empty<byte>(), 0, (2 * (subX + subY)) - 2);
                else
                {
                    long ix = xb.CellIndex;
                    double p0 = p[WrapLong(ix - 1L, w)], p1 = p[WrapLong(ix, w)], p2 = p[WrapLong(ix + 1L, w)];
                    double p3 = p[WrapLong(ix + 2L, w)], p4 = p[WrapLong(ix + 3L, w)];
                    double u0 = xb.Kind == BandKind.Constant ? 0.0 : xb.Start - ix;
                    double u1 = xb.Kind == BandKind.Constant ? 1.0 : xb.End - ix;
                    double triAllow = triFactor * blockLocalAllow[bx, by];
                    bool allowStar = xb.Kind != BandKind.Constant && yb.Kind != BandKind.Constant;
                    var key = new StencilKey(
                        BitConverter.DoubleToInt64Bits(p0), BitConverter.DoubleToInt64Bits(p1),
                        BitConverter.DoubleToInt64Bits(p2), BitConverter.DoubleToInt64Bits(p3), BitConverter.DoubleToInt64Bits(p4),
                        BitConverter.DoubleToInt64Bits(q0), BitConverter.DoubleToInt64Bits(q1),
                        BitConverter.DoubleToInt64Bits(q2), BitConverter.DoubleToInt64Bits(q3), BitConverter.DoubleToInt64Bits(q4),
                        BitConverter.DoubleToInt64Bits(u0), BitConverter.DoubleToInt64Bits(u1),
                        BitConverter.DoubleToInt64Bits(v0), BitConverter.DoubleToInt64Bits(v1),
                        BitConverter.DoubleToInt64Bits(triAllow), subX, subY, allowStar);

                    if (!planCache.TryGetValue(key, out plan))
                    {
                        plan = EvaluateAndCertifyBlockPlan(
                            field, ix, iy, u0, u1, v0, v1, subX, subY, allowStar, absHeight, triAllow, scratch, ref evalCount);
                        planCache[key] = plan;
                    }
                }

                if (!plan.Certified) { plans = null; return false; }
                plans[bx, by] = plan;
                totalTris += plan.TriangleCount;
                if (totalTris > maxOutputTris) { plans = null; return false; }
            }
        }

        return true;
    }

    private static bool VerifyBlockSupportConsistency(
        TextureField field, AxisBand xb, AxisBand yb, out bool fullSupportFlat, out bool edgeExactFlat)
    {
        long ix0 = xb.CellIndex, ix1 = xb.EndCellIndex, iy0 = yb.CellIndex, iy1 = yb.EndCellIndex;
        int w = field.Width, h = field.Height;
        ReadOnlySpan<double> s = field.SamplesSpan;
        double refVal = s[(WrapLong(iy0, h) * w) + WrapLong(ix0, w)];
        fullSupportFlat = true;
        edgeExactFlat = true;

        for (long ky = iy0; ky <= iy1 && fullSupportFlat; ky++)
        {
            int wy1 = WrapLong(ky, h) * w, wy2 = WrapLong(ky + 1L, h) * w;
            for (long kx = ix0; kx <= ix1; kx++)
            {
                int wx1 = WrapLong(kx, w), wx2 = WrapLong(kx + 1L, w);
                if (s[wy1 + wx1] != refVal || s[wy1 + wx2] != refVal || s[wy2 + wx1] != refVal || s[wy2 + wx2] != refVal)
                { fullSupportFlat = false; edgeExactFlat = false; break; }
            }
        }

        bool touchRight = xb.End >= ix1 + 1.0 - 1e-9, touchTop = yb.End >= iy1 + 1.0 - 1e-9;
        if (fullSupportFlat && touchRight)
        {
            int wx1 = WrapLong(ix1 + 1L, w), wx2 = WrapLong(ix1 + 2L, w);
            for (long ky = iy0; ky <= iy1; ky++)
            {
                int wy0 = WrapLong(ky - 1L, h) * w, wy1 = WrapLong(ky, h) * w, wy2 = WrapLong(ky + 1L, h) * w, wy3 = WrapLong(ky + 2L, h) * w;
                bool cellFlat = s[wy1 + wx1] == refVal && s[wy1 + wx2] == refVal && s[wy2 + wx1] == refVal && s[wy2 + wx2] == refVal;
                bool colFlat = s[wy0 + wx1] == refVal && s[wy1 + wx1] == refVal && s[wy2 + wx1] == refVal && s[wy3 + wx1] == refVal;
                if (!cellFlat) edgeExactFlat = false;
                if (!cellFlat && !colFlat) { fullSupportFlat = false; break; }
            }
        }

        if (fullSupportFlat && touchTop)
        {
            int wy1 = WrapLong(iy1 + 1L, h) * w, wy2 = WrapLong(iy1 + 2L, h) * w;
            for (long kx = ix0; kx <= ix1; kx++)
            {
                int wx0 = WrapLong(kx - 1L, w), wx1 = WrapLong(kx, w), wx2 = WrapLong(kx + 1L, w), wx3 = WrapLong(kx + 2L, w);
                bool cellFlat = s[wy1 + wx1] == refVal && s[wy1 + wx2] == refVal && s[wy2 + wx1] == refVal && s[wy2 + wx2] == refVal;
                bool rowFlat = s[wy1 + wx0] == refVal && s[wy1 + wx1] == refVal && s[wy1 + wx2] == refVal && s[wy1 + wx3] == refVal;
                if (!cellFlat) edgeExactFlat = false;
                if (!cellFlat && !rowFlat) { fullSupportFlat = false; break; }
            }
        }

        if (fullSupportFlat && touchRight && touchTop)
        {
            int wx1 = WrapLong(ix1 + 1L, w), wx2 = WrapLong(ix1 + 2L, w);
            int wy1 = WrapLong(iy1 + 1L, h) * w, wy2 = WrapLong(iy1 + 2L, h) * w;
            if (s[wy1 + wx1] != refVal) { fullSupportFlat = false; edgeExactFlat = false; }
            else if (s[wy1 + wx2] != refVal || s[wy2 + wx1] != refVal || s[wy2 + wx2] != refVal) edgeExactFlat = false;
        }

        if (fullSupportFlat || (ix0 == ix1 && iy0 == iy1)) return true;

        for (long ky = iy0; ky <= iy1; ky++)
            for (long kx = ix0; kx <= ix1; kx++)
                for (int dy = -1; dy <= 2; dy++)
                {
                    int rRef = WrapLong(iy0 + dy, h) * w, rCur = WrapLong(ky + dy, h) * w;
                    for (int dx = -1; dx <= 2; dx++)
                        if (s[rCur + WrapLong(kx + dx, w)] != s[rRef + WrapLong(ix0 + dx, w)]) return false;
                }
        return true;
    }

    private static CellPlan EvaluateAndCertifyBlockPlan(
        TextureField field, long ix, long iy, double u0, double u1, double v0, double v1,
        byte subX, byte subY, bool allowStar, double absHeight, double triAllow,
        (long, long)[] scratch, ref int evalCount)
    {
        if (!double.IsFinite(triAllow) || triAllow < 0.0)
            return new CellPlan(false, false, double.PositiveInfinity, Array.Empty<byte>(), 0, 0);

        int w = field.Width, h = field.Height;
        scratch[0] = (ix, iy); scratch[1] = (ix + 1L, iy); scratch[2] = (ix, iy + 1L); scratch[3] = (ix + 1L, iy + 1L);
        double du = (u1 - u0) / subX, dv = (v1 - v0) / subY;
        int gxN = subX + 1, gyN = subY + 1;
        var locS = new double[gxN * gyN];
        for (int j = 0; j < gyN; j++)
        {
            double vTile = (iy + v0 + (j * dv) + 0.5) / h;
            for (int i = 0; i < gxN; i++)
            {
                locS[(j * gxN) + i] = field.SampleRepeatSmooth((ix + u0 + (i * du) + 0.5) / w, vTile);
                evalCount++;
            }
        }

        var modes = new byte[subX * subY];
        double worstBound = 0.0;
        int extraCenters = 0, triCount = 0;

        for (int j = 0; j < subY; j++)
        {
            double y0 = iy + v0 + (j * dv), y1c = iy + v0 + ((j + 1) * dv);
            for (int i = 0; i < subX; i++)
            {
                double x0 = ix + u0 + (i * du), x1c = ix + u0 + ((i + 1) * du);
                var p00 = new Vec2(x0, y0); var p10 = new Vec2(x1c, y0);
                var p01 = new Vec2(x0, y1c); var p11 = new Vec2(x1c, y1c);
                double s00 = locS[(j * gxN) + i], s10 = locS[(j * gxN) + i + 1];
                double s01 = locS[((j + 1) * gxN) + i], s11 = locS[((j + 1) * gxN) + i + 1];

                double b0a = CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(field, p00, p10, p11, s00, s10, s11, scratch, 4, absHeight, triAllow);
                double b0b = double.IsFinite(b0a) && b0a <= triAllow
                    ? CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(field, p00, p11, p01, s00, s11, s01, scratch, 4, absHeight, triAllow)
                    : double.PositiveInfinity;
                double bound0 = Math.Max(b0a, b0b);

                double b1a = CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(field, p00, p10, p01, s00, s10, s01, scratch, 4, absHeight, triAllow);
                double b1b = double.IsFinite(b1a) && b1a <= triAllow
                    ? CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(field, p10, p11, p01, s10, s11, s01, scratch, 4, absHeight, triAllow)
                    : double.PositiveInfinity;
                double bound1 = Math.Max(b1a, b1b);

                double bestDiag = Math.Min(bound0, bound1);
                if (double.IsFinite(bestDiag) && bestDiag <= triAllow)
                { modes[(j * subX) + i] = bound0 <= bound1 ? (byte)0 : (byte)1; if (bestDiag > worstBound) worstBound = bestDiag; triCount += 2; continue; }

                if (allowStar)
                {
                    var pc = new Vec2(0.5 * (x0 + x1c), 0.5 * (y0 + y1c));
                    double sc = field.SampleRepeatSmooth((pc.X + 0.5) / w, (pc.Y + 0.5) / h);
                    evalCount++;
                    double st0 = CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(field, p00, p10, pc, s00, s10, sc, scratch, 4, absHeight, triAllow);
                    double st1 = double.IsFinite(st0) && st0 <= triAllow
                        ? CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(field, p10, p11, pc, s10, s11, sc, scratch, 4, absHeight, triAllow)
                        : double.PositiveInfinity;
                    double st2 = double.IsFinite(st1) && st1 <= triAllow
                        ? CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(field, p11, p01, pc, s11, s01, sc, scratch, 4, absHeight, triAllow)
                        : double.PositiveInfinity;
                    double st3 = double.IsFinite(st2) && st2 <= triAllow
                        ? CellBernsteinCertificate.EvaluateTriangleCellWiseBernstein(field, p01, p00, pc, s01, s00, sc, scratch, 4, absHeight, triAllow)
                        : double.PositiveInfinity;
                    double starBound = Math.Max(Math.Max(st0, st1), Math.Max(st2, st3));
                    if (double.IsFinite(starBound) && starBound <= triAllow)
                    { modes[(j * subX) + i] = 2; if (starBound > worstBound) worstBound = starBound; extraCenters++; triCount += 4; continue; }
                }

                return new CellPlan(false, false, double.PositiveInfinity, Array.Empty<byte>(), 0, 0);
            }
        }

        return new CellPlan(true, false, worstBound, modes, extraCenters, triCount);
    }

    private static void BuildAxisCoordinates(
        List<AxisBand> bands, int stepSub, int shoulderSub, out double[] coords, out int[] bandStartIdx, out int[] bandSubs)
    {
        bandStartIdx = new int[bands.Count]; bandSubs = new int[bands.Count];
        int totalIntervals = 0;
        for (int i = 0; i < bands.Count; i++)
        {
            bandStartIdx[i] = totalIntervals;
            int sub = bands[i].Kind == BandKind.Constant ? 1 : (bands[i].Kind == BandKind.Step ? stepSub : shoulderSub);
            bandSubs[i] = sub; totalIntervals += sub;
        }

        coords = new double[totalIntervals + 1]; coords[0] = bands[0].Start;
        int write = 0;
        for (int i = 0; i < bands.Count; i++)
        {
            AxisBand b = bands[i]; int sub = bandSubs[i]; double span = b.End - b.Start;
            for (int s = 1; s <= sub; s++) { write++; coords[write] = s == sub ? b.End : b.Start + (span * (s / (double)sub)); }
        }
    }

    private static int WrapLong(long index, int length) { long r = index % length; return (int)(r < 0 ? r + length : r); }
}
