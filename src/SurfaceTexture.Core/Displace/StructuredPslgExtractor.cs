using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Extracts structural PSLGs, marching-squares contours and crease chains.</summary>
internal static class StructuredPslgExtractor
{
    internal static void ExtractStructuralPslg(
        TextureField field,
        double xDomMin,
        double xDomMax,
        double yDomMin,
        double yDomMax,
        double absHeight,
        double globalBaseAllow,
        bool periodicBoundaries,
        out List<Vec2> outVertices,
        out List<Segment2> outSegments,
        out int[,]? cellComponentMap,
        out long mapIx0,
        out long mapIy0,
        ref StructuredTextureRegions.EvalStats stats)
    {
        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;

        long ixStart = (long)Math.Floor(xDomMin - 1e-9);
        long ixEnd = (long)Math.Ceiling(xDomMax + 1e-9);
        long iyStart = (long)Math.Floor(yDomMin - 1e-9);
        long iyEnd = (long)Math.Ceiling(yDomMax + 1e-9);
        int gw = (int)(ixEnd - ixStart + 1L);
        int gh = (int)(iyEnd - iyStart + 1L);
        mapIx0 = ixStart;
        mapIy0 = iyStart;

        int cw = Math.Max(0, gw - 1);
        int ch = Math.Max(0, gh - 1);

        var gridS = new double[gw * gh];
        for (int gy = 0; gy < gh; gy++)
        {
            int wy = StructuredTextureRegions.WrapIndex(iyStart + gy, h);
            int row = wy * w;
            int dst = gy * gw;
            for (int gx = 0; gx < gw; gx++)
            {
                gridS[dst + gx] = samples[row + StructuredTextureRegions.WrapIndex(ixStart + gx, w)];
            }
        }

        // Step 1: Detect connected flat plateau and trough components.
        double flatCellTolNorm = Math.Min(0.12, (0.65 * globalBaseAllow) / Math.Max(1e-12, absHeight));
        double compRangeTolNorm = Math.Min(0.16, (0.90 * globalBaseAllow) / Math.Max(1e-12, absHeight));

        var cellMin = new double[cw * ch];
        var cellMax = new double[cw * ch];
        var isFlatCell = new bool[cw * ch];
        cellComponentMap = new int[cw, ch];
        for (int y = 0; y < ch; y++)
        {
            for (int x = 0; x < cw; x++)
            {
                cellComponentMap[x, y] = -1;
                double s00 = gridS[(y * gw) + x];
                double s10 = gridS[(y * gw) + x + 1];
                double s01 = gridS[((y + 1) * gw) + x];
                double s11 = gridS[((y + 1) * gw) + x + 1];
                double lo = Math.Min(Math.Min(s00, s10), Math.Min(s01, s11));
                double hi = Math.Max(Math.Max(s00, s10), Math.Max(s01, s11));
                int idx = (y * cw) + x;
                cellMin[idx] = lo;
                cellMax[idx] = hi;
                isFlatCell[idx] = (hi - lo) <= flatCellTolNorm;
            }
        }

        var compRanges = new List<(double Min, double Max, int Count, bool TouchesHigher, bool TouchesLower)>();
        var queue = new Queue<int>();
        for (int y = 0; y < ch; y++)
        {
            for (int x = 0; x < cw; x++)
            {
                int startIdx = (y * cw) + x;
                if (!isFlatCell[startIdx] || cellComponentMap[x, y] >= 0)
                {
                    continue;
                }

                int compId = compRanges.Count;
                double cMin = cellMin[startIdx];
                double cMax = cellMax[startIdx];
                int count = 0;
                bool touchesHigher = false;
                bool touchesLower = false;

                cellComponentMap[x, y] = compId;
                queue.Enqueue(startIdx);
                while (queue.Count > 0)
                {
                    int cur = queue.Dequeue();
                    int cx = cur % cw;
                    int cy = cur / cw;
                    count++;

                    for (int dir = 0; dir < 4; dir++)
                    {
                        int nx = cx + (dir == 0 ? 1 : dir == 1 ? -1 : 0);
                        int ny = cy + (dir == 2 ? 1 : dir == 3 ? -1 : 0);
                        if (nx < 0 || nx >= cw || ny < 0 || ny >= ch)
                        {
                            continue;
                        }

                        int nIdx = (ny * cw) + nx;
                        if (cellComponentMap[nx, ny] >= 0)
                        {
                            continue;
                        }

                        if (!isFlatCell[nIdx])
                        {
                            double nMid = 0.5 * (cellMin[nIdx] + cellMax[nIdx]);
                            if (nMid > cMax) touchesHigher = true;
                            if (nMid < cMin) touchesLower = true;
                            continue;
                        }

                        double candMin = Math.Min(cMin, cellMin[nIdx]);
                        double candMax = Math.Max(cMax, cellMax[nIdx]);
                        if ((candMax - candMin) <= compRangeTolNorm)
                        {
                            cMin = candMin;
                            cMax = candMax;
                            cellComponentMap[nx, ny] = compId;
                            queue.Enqueue(nIdx);
                        }
                    }
                }

                compRanges.Add((cMin, cMax, count, touchesHigher, touchesLower));
            }
        }

        // Step 2: Select non-redundant shoulder iso-levels from detected flat components.
        double flatMarginNorm = Math.Min(0.03, Math.Max(1.0 / 255.0, (0.45 * globalBaseAllow) / Math.Max(1e-12, absHeight)));
        var rawLevels = new List<double>();
        for (int i = 0; i < compRanges.Count; i++)
        {
            var comp = compRanges[i];
            if (comp.Count < 4)
            {
                continue;
            }

            if (comp.TouchesHigher)
            {
                rawLevels.Add(Math.Clamp(comp.Max + flatMarginNorm, 1e-4, 1.0 - 1e-4));
            }

            if (comp.TouchesLower)
            {
                rawLevels.Add(Math.Clamp(comp.Min - flatMarginNorm, 1e-4, 1.0 - 1e-4));
            }
        }

        rawLevels.Sort();
        var isoLevels = new List<double>();
        double minLevelGap = Math.Max(0.04, 1.8 * flatMarginNorm);
        for (int i = 0; i < rawLevels.Count; i++)
        {
            if (isoLevels.Count == 0 || (rawLevels[i] - isoLevels[^1]) >= minLevelGap)
            {
                isoLevels.Add(rawLevels[i]);
            }
        }

        // Cap shoulder count to keep contours crisp and non-crowded; add midpoint level only across steep gaps.
        if (isoLevels.Count > 4)
        {
            isoLevels = new List<double> { isoLevels[0], isoLevels[isoLevels.Count / 2], isoLevels[^1] };
        }
        else if (isoLevels.Count == 2 && absHeight * (isoLevels[1] - isoLevels[0]) > 4.0 * globalBaseAllow)
        {
            isoLevels.Insert(1, 0.5 * (isoLevels[0] + isoLevels[1]));
        }

        var rawChains = new List<List<Vec2>>();
        var rawChainIsCrease = new List<bool>();

        // Extract Marching-Squares shoulder chains at each monotonic iso-level.
        for (int li = 0; li < isoLevels.Count; li++)
        {
            ExtractMarchingSquaresPolylines(
                gridS,
                gw,
                gh,
                ixStart,
                iyStart,
                isoLevels[li],
                rawChains,
                rawChainIsCrease);
        }

        // Step 3: Extract ridge/valley crease chains in non-flat regions (for diamond knurls, weave seams, crests).
        ExtractCreaseChains(
            field,
            ixStart,
            iyStart,
            gw,
            gh,
            cellComponentMap,
            compRanges,
            absHeight,
            globalBaseAllow,
            rawChains,
            rawChainIsCrease);

        // Step 4: Simplify each chain with error-bounded DP and planarize into clean PSLG segments.
        double dpHeightTol = 0.35 * globalBaseAllow;
        var clippedSegments = new List<(Vec2 A, Vec2 B)>();

        for (int ci = 0; ci < rawChains.Count; ci++)
        {
            List<Vec2> chain = rawChains[ci];
            if (chain.Count < 2)
            {
                continue;
            }

            bool isCrease = rawChainIsCrease[ci];
            double dpGeomTol = isCrease ? 0.35 : 0.40;
            List<Vec2> simplified = StructuredPolylineChainBuilder.SimplifyPolylineErrorBounded(
                field,
                chain,
                absHeight,
                dpGeomTol,
                dpHeightTol,
                ref stats.TextureSampleEvaluations);

            for (int k = 0; k + 1 < simplified.Count; k++)
            {
                if (StructuredPolylineChainBuilder.TryClipSegmentToRect(
                        simplified[k],
                        simplified[k + 1],
                        xDomMin,
                        xDomMax,
                        yDomMin,
                        yDomMax,
                        out Vec2 ca,
                        out Vec2 cb))
                {
                    clippedSegments.Add((ca, cb));
                }
            }
        }

        // Add domain outer boundary segments (preserving periodic boundary coordinates if canonical tile).
        StructuredPslgPlanarizer.PlanarizePslg(
            clippedSegments,
            xDomMin,
            xDomMax,
            yDomMin,
            yDomMax,
            periodicBoundaries,
            out outVertices,
            out outSegments);
    }

    internal static void ExtractMarchingSquaresPolylines(
        double[] gridS,
        int gw,
        int gh,
        long ixStart,
        long iyStart,
        double level,
        List<List<Vec2>> outChains,
        List<bool> outIsCrease)
    {
        var edgeSegs = new List<(Vec2 A, Vec2 B)>();

        static double EdgeFrac(double a, double b, double lvl)
        {
            double d = b - a;
            if (Math.Abs(d) <= 1e-15)
            {
                return 0.5;
            }

            return Math.Clamp((lvl - a) / d, 1e-4, 1.0 - 1e-4);
        }

        for (int gy = 0; gy < gh - 1; gy++)
        {
            double y0 = iyStart + gy;
            double y1 = y0 + 1.0;
            int row0 = gy * gw;
            int row1 = (gy + 1) * gw;

            for (int gx = 0; gx < gw - 1; gx++)
            {
                double x0 = ixStart + gx;
                double x1 = x0 + 1.0;

                double s0 = gridS[row0 + gx];     // BL (x0, y0)
                double s1 = gridS[row0 + gx + 1]; // BR (x1, y0)
                double s2 = gridS[row1 + gx + 1]; // TR (x1, y1)
                double s3 = gridS[row1 + gx];     // TL (x0, y1)

                int mask = (s0 >= level ? 1 : 0)
                         | (s1 >= level ? 2 : 0)
                         | (s2 >= level ? 4 : 0)
                         | (s3 >= level ? 8 : 0);

                if (mask == 0 || mask == 15)
                {
                    continue;
                }

                Vec2 pBot = new(x0 + EdgeFrac(s0, s1, level), y0);
                Vec2 pRight = new(x1, y0 + EdgeFrac(s1, s2, level));
                Vec2 pTop = new(x0 + EdgeFrac(s3, s2, level), y1);
                Vec2 pLeft = new(x0, y0 + EdgeFrac(s0, s3, level));

                switch (mask)
                {
                    case 1:
                    case 14:
                        edgeSegs.Add((pLeft, pBot));
                        break;
                    case 2:
                    case 13:
                        edgeSegs.Add((pBot, pRight));
                        break;
                    case 3:
                    case 12:
                        edgeSegs.Add((pLeft, pRight));
                        break;
                    case 4:
                    case 11:
                        edgeSegs.Add((pRight, pTop));
                        break;
                    case 6:
                    case 9:
                        edgeSegs.Add((pBot, pTop));
                        break;
                    case 7:
                    case 8:
                        edgeSegs.Add((pLeft, pTop));
                        break;
                    case 5:
                    {
                        double center = 0.25 * (s0 + s1 + s2 + s3);
                        if (center >= level)
                        {
                            edgeSegs.Add((pLeft, pTop));
                            edgeSegs.Add((pBot, pRight));
                        }
                        else
                        {
                            edgeSegs.Add((pLeft, pBot));
                            edgeSegs.Add((pRight, pTop));
                        }

                        break;
                    }
                    case 10:
                    {
                        double center = 0.25 * (s0 + s1 + s2 + s3);
                        if (center >= level)
                        {
                            edgeSegs.Add((pLeft, pBot));
                            edgeSegs.Add((pRight, pTop));
                        }
                        else
                        {
                            edgeSegs.Add((pLeft, pTop));
                            edgeSegs.Add((pBot, pRight));
                        }

                        break;
                    }
                }
            }
        }

        StructuredPolylineChainBuilder.StitchSegmentsIntoChains(edgeSegs, isCrease: false, outChains, outIsCrease);
    }

    internal static void ExtractCreaseChains(
        TextureField field,
        long ixStart,
        long iyStart,
        int gw,
        int gh,
        int[,] cellComponentMap,
        List<(double Min, double Max, int Count, bool TouchesHigher, bool TouchesLower)> compRanges,
        double absHeight,
        double globalBaseAllow,
        List<List<Vec2>> outChains,
        List<bool> outIsCrease)
    {
        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;

        // Polarity: 0 = none, +1 = ridge crest, -1 = valley trough.
        // Direction bitmask: 1=H(1,0), 2=V(0,1), 4=D1(1,1), 8=D2(1,-1).
        var polarity = new sbyte[gw * gh];
        var dirMask = new byte[gw * gh];
        double creaseTolNorm = Math.Max(2.0 / 255.0, (0.65 * globalBaseAllow) / Math.Max(1e-12, absHeight));

        for (int gy = 0; gy < gh; gy++)
        {
            long iy = iyStart + gy;
            int yM = StructuredTextureRegions.WrapIndex(iy - 1L, h);
            int y0 = StructuredTextureRegions.WrapIndex(iy, h);
            int yP = StructuredTextureRegions.WrapIndex(iy + 1L, h);

            for (int gx = 0; gx < gw; gx++)
            {
                if (StructuredPolylineChainBuilder.IsInsideLargeFlatComponent(gx, gy, cellComponentMap, compRanges))
                {
                    continue;
                }

                long ix = ixStart + gx;
                int xM = StructuredTextureRegions.WrapIndex(ix - 1L, w);
                int x0 = StructuredTextureRegions.WrapIndex(ix, w);
                int xP = StructuredTextureRegions.WrapIndex(ix + 1L, w);

                double c = samples[(y0 * w) + x0];
                double l = samples[(y0 * w) + xM];
                double r = samples[(y0 * w) + xP];
                double d = samples[(yM * w) + x0];
                double u = samples[(yP * w) + x0];
                double dl = samples[(yM * w) + xM];
                double ur = samples[(yP * w) + xP];
                double ul = samples[(yP * w) + xM];
                double dr = samples[(yM * w) + xP];

                double bestScore = 0.0;
                sbyte bestPol = 0;
                byte mask = 0;

                // Axis H(1,0): perpendicular is V (u, d).
                StructuredPolylineChainBuilder.CheckCreaseDir(c, d, u, creaseTolNorm, 1, ref mask, ref bestPol, ref bestScore);
                // Axis V(0,1): perpendicular is H (l, r).
                StructuredPolylineChainBuilder.CheckCreaseDir(c, l, r, creaseTolNorm, 2, ref mask, ref bestPol, ref bestScore);
                // Diagonal D1(1,1): perpendicular is D2 (dr, ul).
                StructuredPolylineChainBuilder.CheckCreaseDir(c, dr, ul, creaseTolNorm, 4, ref mask, ref bestPol, ref bestScore);
                // Diagonal D2(1,-1): perpendicular is D1 (dl, ur).
                StructuredPolylineChainBuilder.CheckCreaseDir(c, dl, ur, creaseTolNorm, 8, ref mask, ref bestPol, ref bestScore);

                if (bestPol != 0)
                {
                    int idx = (gy * gw) + gx;
                    polarity[idx] = bestPol;
                    dirMask[idx] = mask;
                }
            }
        }

        var creaseSegs = new List<(Vec2 A, Vec2 B)>();
        for (int gy = 0; gy < gh; gy++)
        {
            for (int gx = 0; gx < gw; gx++)
            {
                int idx = (gy * gw) + gx;
                sbyte p = polarity[idx];
                if (p == 0)
                {
                    continue;
                }

                byte m = dirMask[idx];
                Vec2 a = new(ixStart + gx, iyStart + gy);

                // Link H(1,0), V(0,1), D1(1,1), D2(1,-1) forward neighbors.
                if ((m & 1) != 0 && gx + 1 < gw)
                {
                    int n = idx + 1;
                    if (polarity[n] == p && (dirMask[n] & 1) != 0)
                    {
                        creaseSegs.Add((a, new Vec2(a.X + 1.0, a.Y)));
                    }
                }

                if ((m & 2) != 0 && gy + 1 < gh)
                {
                    int n = idx + gw;
                    if (polarity[n] == p && (dirMask[n] & 2) != 0)
                    {
                        creaseSegs.Add((a, new Vec2(a.X, a.Y + 1.0)));
                    }
                }

                if ((m & 4) != 0 && gx + 1 < gw && gy + 1 < gh)
                {
                    int n = idx + gw + 1;
                    if (polarity[n] == p && (dirMask[n] & 4) != 0)
                    {
                        // Skip diagonal if already chained orthogonally through an H+V corner.
                        bool orthH = (m & 1) != 0 && polarity[idx + 1] == p && polarity[n] == p;
                        bool orthV = (m & 2) != 0 && polarity[idx + gw] == p && polarity[n] == p;
                        if (!orthH && !orthV)
                        {
                            creaseSegs.Add((a, new Vec2(a.X + 1.0, a.Y + 1.0)));
                        }
                    }
                }

                if ((m & 8) != 0 && gx + 1 < gw && gy - 1 >= 0)
                {
                    int n = idx - gw + 1;
                    if (polarity[n] == p && (dirMask[n] & 8) != 0)
                    {
                        bool orthH = (m & 1) != 0 && polarity[idx + 1] == p && polarity[n] == p;
                        bool orthV = (m & 2) != 0 && polarity[idx - gw] == p && polarity[n] == p;
                        if (!orthH && !orthV)
                        {
                            creaseSegs.Add((a, new Vec2(a.X + 1.0, a.Y - 1.0)));
                        }
                    }
                }
            }
        }

        StructuredPolylineChainBuilder.StitchSegmentsIntoChains(creaseSegs, isCrease: true, outChains, outIsCrease);
    }
}
