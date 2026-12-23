using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Stage-2 sub-cell residual auditing and witness-site polishing.</summary>
internal static class TinStage2SubCellPolisher
{
    internal readonly record struct PolishCandidate(
        int TriIndex,
        int V0,
        int V1,
        int V2,
        double BestX,
        double BestY,
        double LocalAllow);

    internal static int WrapTexelCoord(long idx, int dim)
    {
        int r = (int)(idx % dim);
        return r < 0 ? r + dim : r;
    }


    internal static void AssessUncertifiedLeafSubCells(DataDependentTinMesh mesh, 
        int t,
        DemandFieldIndex index,
        double absHeight,
        double errorAllowanceMm,
        bool enableNarrowAFastPath,
        Span<(long Ix, long Iy)> cellScratch,
        Span<Vec2> clippedPoly,
        Span<Vec2> clipTmp,
        ref int sampleEvaluations,
        ref DataDependentTinMesh.Stage2StatsAccumulator statsAcc,
        out bool certified,
        out double certBoundMm,
        out double localAllow,
        out double worstMm,
        out double bestX,
        out double bestY)
    {
        statsAcc.LeafAssessments++;
        mesh.GetTriangleCoords(t, out Vec2 p0, out Vec2 p1, out Vec2 p2, out double s0, out double s1, out double s2, out _, out _, out _, out _);

        TextureField field = mesh._tinField.Field;
        int w = field.Width;
        int h = field.Height;
        ReadOnlySpan<double> samples = field.SamplesSpan;

        int cellCount = StructuredTexelCellRange.EnumerateTriangleCells(
            p0, p1, p2, cellScratch, samples, w, h, out double triMinS, out double triMaxS);
        localAllow = TinGreedyEntryAndScanline.ComputeLeafMinLocalAllowance(mesh, index, cellScratch, cellCount, errorAllowanceMm);

        double priorObs = Math.Max(0.0, mesh._triangles[t].ObservedResidualMm);
        bestX = (p0.X + p1.X + p2.X) / 3.0;
        bestY = (p0.Y + p1.Y + p2.Y) / 3.0;
        worstMm = 0.0;

        if (cellCount > 0 && double.IsFinite(triMinS) && double.IsFinite(triMaxS))
        {
            double envMinS = Math.Min(triMinS, Math.Min(s0, Math.Min(s1, s2)));
            double envMaxS = Math.Max(triMaxS, Math.Max(s0, Math.Max(s1, s2)));
            double triRangeMm = absHeight * Math.Max(0.0, envMaxS - envMinS);
            double rangeBoundMm = Math.Max(triRangeMm, priorObs);
            if (double.IsFinite(rangeBoundMm) && rangeBoundMm <= localAllow)
            {
                statsAcc.LeafRangeShortCircuits++;
                certified = true;
                certBoundMm = rangeBoundMm;
                worstMm = priorObs;
                return;
            }
        }

        double denom = ((p1.X - p0.X) * (p2.Y - p0.Y)) - ((p1.Y - p0.Y) * (p2.X - p0.X));
        if (Math.Abs(denom) <= 1e-18)
        {
            certified = false;
            certBoundMm = double.NaN;
            return;
        }

        double ds1 = s1 - s0;
        double ds2 = s2 - s0;
        double gx = ((ds1 * (p2.Y - p0.Y)) - (ds2 * (p1.Y - p0.Y))) / denom;
        double gy = (((p1.X - p0.X) * ds2) - ((p2.X - p0.X) * ds1)) / denom;
        double invW = 1.0 / w;
        double invH = 1.0 / h;
        double invDenom = 1.0 / denom;

        // Non-enumerable footprint (> 1024 cells): probe centroid + edge midpoints for witness persistence,
        // keeping CertifiedBoundMm = NaN (never claiming proof).
        if (cellCount <= 0 || cellCount > cellScratch.Length)
        {
            certified = false;
            certBoundMm = double.NaN;
            for (int pi = 0; pi < 4; pi++)
            {
                double qx = pi switch
                {
                    0 => bestX,
                    1 => 0.5 * (p0.X + p1.X),
                    2 => 0.5 * (p1.X + p2.X),
                    _ => 0.5 * (p2.X + p0.X),
                };
                double qy = pi switch
                {
                    0 => bestY,
                    1 => 0.5 * (p0.Y + p1.Y),
                    2 => 0.5 * (p1.Y + p2.Y),
                    _ => 0.5 * (p2.Y + p0.Y),
                };
                double sLin = s0 + (gx * (qx - p0.X)) + (gy * (qy - p0.Y));
                double sAct = TinGreedyEntryAndScanline.SampleStage2ScalarAtTexelCoord(mesh, field, qx, qy, invW, invH, ref sampleEvaluations);
                double err = absHeight * Math.Abs(sAct - sLin);
                if (err > worstMm)
                {
                    worstMm = err;
                    bestX = qx;
                    bestY = qy;
                }
            }

            return;
        }

        bool allCellsCertified = true;
        double maxCellBoundMm = 0.0;
        const double Step = 0.125;

        double triLinMin = Math.Min(s0, Math.Min(s1, s2));
        double triLinMax = Math.Max(s0, Math.Max(s1, s2));
        double dx1 = p1.X - p0.X, dy1 = p1.Y - p0.Y, dx2 = p2.X - p0.X, dy2 = p2.Y - p0.Y;
        double cellEpsPad = (Math.Abs(gx) * CellBernsteinCertificate.ComputeDefaultTexelPad(p0.X, p1.X, p2.X, w)) + (Math.Abs(gy) * CellBernsteinCertificate.ComputeDefaultTexelPad(p0.Y, p1.Y, p2.Y, h));

        for (int ci = 0; ci < cellCount; ci++)
        {
            statsAcc.CellsVisited++;
            (long ix0, long iy0) = cellScratch[ci];

            // Slice A2: L0 pre-clip conservative 2x2 texel hull vs intersected triangle/cell linear range.
            // Uses formal 1.00 * localAllow upper-bound certification contract; cells exceeding it proceed
            // unchanged to polygon clip, Bernstein, and 0.125-texel witness search.
            if (enableNarrowAFastPath &&
                CellBernsteinCertificate.TryCertifyUnclippedCellLinearHullMm(
                    samples, w, h, p0, s0, gx, gy, triLinMin, triLinMax, ix0, iy0, absHeight, localAllow, cellEpsPad, out double l0BoundMm))
            {
                statsAcc.L0UnclippedHullCertifications++;
                if (l0BoundMm > maxCellBoundMm)
                {
                    maxCellBoundMm = l0BoundMm;
                }

                continue;
            }

            statsAcc.CellPolygonClips++;
            int n = StructuredTexelCellRange.ClipTriangleToTexelCell(
                p0, p1, p2, ix0, iy0, clippedPoly, clipTmp);
            if (n < 3)
            {
                continue;
            }

            double cellBoundMm = CellBernsteinCertificate.EvaluateSingleCellBernsteinBoundMm(
                field, p0, s0, gx, gy, ix0, iy0, clippedPoly.Slice(0, n), absHeight, localAllow, out bool usedDegree6);
            if (usedDegree6)
            {
                statsAcc.Degree6BernsteinEvaluations++;
            }

            if (cellBoundMm <= localAllow)
            {
                if (usedDegree6)
                {
                    statsAcc.Degree6BernsteinCertifications++;
                }
                else
                {
                    statsAcc.ClippedHullCertifications++;
                }

                if (cellBoundMm > maxCellBoundMm)
                {
                    maxCellBoundMm = cellBoundMm;
                }

                continue;
            }

            allCellsCertified = false;
            statsAcc.UncertifiedCellsProbed++;

            // 1. Probe all clipped polygon vertices and clipped polygon edge midpoints.
            for (int pk = 0; pk < n; pk++)
            {
                Vec2 va = clippedPoly[pk];
                Vec2 vb = clippedPoly[(pk + 1) % n];

                double sLinV = s0 + (gx * (va.X - p0.X)) + (gy * (va.Y - p0.Y));
                double sActV = TinGreedyEntryAndScanline.SampleStage2ScalarAtTexelCoord(mesh, field, va.X, va.Y, invW, invH, ref sampleEvaluations);
                double errV = absHeight * Math.Abs(sActV - sLinV);
                if (errV > worstMm)
                {
                    worstMm = errV;
                    bestX = va.X;
                    bestY = va.Y;
                }

                double mx = 0.5 * (va.X + vb.X);
                double my = 0.5 * (va.Y + vb.Y);
                double sLinM = s0 + (gx * (mx - p0.X)) + (gy * (my - p0.Y));
                double sActM = TinGreedyEntryAndScanline.SampleStage2ScalarAtTexelCoord(mesh, field, mx, my, invW, invH, ref sampleEvaluations);
                double errM = absHeight * Math.Abs(sActM - sLinM);
                if (errM > worstMm)
                {
                    worstMm = errM;
                    bestX = mx;
                    bestY = my;
                }
            }

            // 2. Slice A1: Probe global-phase 0.125-texel lattice points inside T intersect C_{ix0, iy0},
            // clamped via range-safe double-before-int barycentric row-scanline bounds when enableNarrowAFastPath is enabled.
            DataDependentTinMesh.SubCellScanlinePlan rowPlan = enableNarrowAFastPath
                ? TinGreedyEntryAndScanline.PrepareSubCellScanlinePlan(p0, p1, p2, ix0, iy0)
                : DataDependentTinMesh.SubCellScanlinePlan.Unpruned;

            for (int ky = rowPlan.KyLo; ky <= rowPlan.KyHi; ky++)
            {
                double qy = iy0 + (ky * Step);
                int kxLo = 0;
                int kxHi = 8;
                if (rowPlan.UsePruning)
                {
                    TinGreedyEntryAndScanline.ComputeSubCellRowInterval(in rowPlan, p0, qy, out kxLo, out kxHi);
                }

                for (int kx = kxLo; kx <= kxHi; kx++)
                {
                    statsAcc.LatticeCandidatesVisited++;
                    double qx = ix0 + (kx * Step);
                    double w1 = (((qx - p0.X) * dy2) - ((qy - p0.Y) * dx2)) * invDenom;
                    if (w1 < -1e-12) continue;
                    double w2 = ((dx1 * (qy - p0.Y)) - (dy1 * (qx - p0.X))) * invDenom;
                    if (w2 < -1e-12) continue;
                    double w0 = 1.0 - w1 - w2;
                    if (w0 < -1e-12) continue;

                    statsAcc.LatticeInteriorEvaluations++;
                    double sLin = (w0 * s0) + (w1 * s1) + (w2 * s2);
                    double sAct = TinGreedyEntryAndScanline.SampleStage2ScalarAtTexelCoord(mesh, field, qx, qy, invW, invH, ref sampleEvaluations);
                    double err = absHeight * Math.Abs(sAct - sLin);
                    if (err > worstMm)
                    {
                        worstMm = err;
                        bestX = qx;
                        bestY = qy;
                    }
                }
            }
        }

        double polyBoundMm = Math.Max(maxCellBoundMm, Math.Max(priorObs, worstMm));
        if (allCellsCertified && double.IsFinite(polyBoundMm) && polyBoundMm <= localAllow)
        {
            certified = true;
            certBoundMm = polyBoundMm;
        }
        else
        {
            certified = false;
            certBoundMm = double.NaN;
        }
    }

    internal static bool TryInsertPolishWitnessSite(DataDependentTinMesh mesh, 
        int t,
        double bx,
        double by,
        double minDist2,
        double minAltStop,
        List<int> cavityTris,
        ref int sampleEvaluations)
    {
        DataDependentTinMesh.TriNode tri = mesh._triangles[t];
        double area2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, tri.V2);
        TinSite v0 = mesh._vertices[tri.V0];
        TinSite v1 = mesh._vertices[tri.V1];
        TinSite v2 = mesh._vertices[tri.V2];
        double l0 = Math.Sqrt(((v2.X - v1.X) * (v2.X - v1.X)) + ((v2.Y - v1.Y) * (v2.Y - v1.Y)));
        double l1 = Math.Sqrt(((v0.X - v2.X) * (v0.X - v2.X)) + ((v0.Y - v2.Y) * (v0.Y - v2.Y)));
        double l2 = Math.Sqrt(((v1.X - v0.X) * (v1.X - v0.X)) + ((v1.Y - v0.Y) * (v1.Y - v0.Y)));
        double maxEdge = Math.Max(l0, Math.Max(l1, l2));
        double minAlt = area2 / Math.Max(1e-12, maxEdge);

        if (maxEdge <= Math.Sqrt(minDist2) * 2.0 || area2 <= mesh._minCrossTexel * 16.0)
        {
            return false;
        }

        int splitEdge = -1;
        if (bx <= mesh._xDomMin + 0.04) splitEdge = TinBoundaryEdgeRefiner.FindOuterEdgeOnSide(mesh, tri, DataDependentTinMesh.BoundarySide.Left);
        if (splitEdge < 0 && bx >= mesh._xDomMax - 0.04) splitEdge = TinBoundaryEdgeRefiner.FindOuterEdgeOnSide(mesh, tri, DataDependentTinMesh.BoundarySide.Right);
        if (splitEdge < 0 && by <= mesh._yDomMin + 0.04) splitEdge = TinBoundaryEdgeRefiner.FindOuterEdgeOnSide(mesh, tri, DataDependentTinMesh.BoundarySide.Bottom);
        if (splitEdge < 0 && by >= mesh._yDomMax - 0.04) splitEdge = TinBoundaryEdgeRefiner.FindOuterEdgeOnSide(mesh, tri, DataDependentTinMesh.BoundarySide.Top);

        if (splitEdge < 0)
        {
            double w0 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V1, tri.V2, bx, by) / Math.Max(1e-20, area2);
            double w1 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V2, tri.V0, bx, by) / Math.Max(1e-20, area2);
            double w2 = TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, bx, by) / Math.Max(1e-20, area2);
            double d0 = Math.Abs(w0) * area2 / Math.Max(1e-12, l0);
            double d1 = Math.Abs(w1) * area2 / Math.Max(1e-12, l1);
            double d2 = Math.Abs(w2) * area2 / Math.Max(1e-12, l2);
            if (d0 <= 0.10 && w0 < 0.025) splitEdge = 0;
            if (d1 <= 0.10 && w1 < 0.025 && (splitEdge < 0 || d1 < d0)) splitEdge = 1;
            if (d2 <= 0.10 && w2 < 0.025 && (splitEdge < 0 || d2 < Math.Min(d0, d1))) splitEdge = 2;
        }

        bool inserted = false;
        if (splitEdge >= 0)
        {
            inserted = TinSiteInsertionAndFlips.TrySplitEdgeForTinSite(mesh, 
                t, splitEdge, bx, by, minDist2, useDelaunay: true, cavityTris, out _, ref sampleEvaluations, null);
        }

        if (!inserted && minAlt >= Math.Max(minAltStop, 0.03 * maxEdge))
        {
            inserted = TinSiteInsertionAndFlips.TryInsertInteriorForTinSite(mesh, 
                t, bx, by, minDist2, useDelaunay: true, cavityTris, out _, ref sampleEvaluations);
        }

        if (!inserted)
        {
            int longestEdge = l0 >= l1 && l0 >= l2 ? 0 : (l1 >= l2 ? 1 : 2);
            DataDependentTinMesh.GetEdgeVertices(mesh._triangles[t], longestEdge, out int la, out int lb);
            double mx = 0.5 * (mesh._vertices[la].X + mesh._vertices[lb].X);
            double my = 0.5 * (mesh._vertices[la].Y + mesh._vertices[lb].Y);
            cavityTris.Clear();
            inserted = TinSiteInsertionAndFlips.TrySplitEdgeForTinSite(mesh, 
                t, longestEdge, mx, my, minDist2, useDelaunay: true, cavityTris, out _, ref sampleEvaluations, null);
        }

        return inserted;
    }

    internal static void PolishUncertifiedLeaves(DataDependentTinMesh mesh, 
        DemandFieldIndex index,
        double absHeight,
        double errorAllowanceMm,
        double minSubTexelSpan,
        int maxOutputTriangles,
        int maxResidualRefinementOps,
        bool enableNarrowAFastPath,
        ref int residualRefinementOps,
        ref TinStopReason stopReason,
        ref int sampleEvaluations,
        ref DataDependentTinMesh.Stage2StatsAccumulator statsAcc)
    {
        // Priority-driven Stage-2 witness polish (Step = 0.125 texel, single initial scan + cavity-incremental
        // re-assessment), worst-ratio-first. Finite evaluations stay SAMPLED_ONLY unless proven by E3 Bernstein.
        int polishBudget = Math.Max(2000, maxOutputTriangles / 8), polishInserts = 0;
        double minDist2 = Math.Max(1e-6, minSubTexelSpan * minSubTexelSpan), minAltStop = Math.Max(0.02, minSubTexelSpan);

        Span<(long Ix, long Iy)> cellScratch = stackalloc (long Ix, long Iy)[1024];
        Span<Vec2> clippedPoly = stackalloc Vec2[8];
        Span<Vec2> clipTmp = stackalloc Vec2[8];

        var pq = new PriorityQueue<PolishCandidate, (double NegRatio, int TriIndex)>(64);
        var unresolvedObligations = new Dictionary<int, double>(32);
        var cavityTris = new List<int>(16);
        var touchedSet = new HashSet<int>();
        var touchedList = new List<int>(32);

        void RecordTouched(int idx)
        {
            if (idx >= 0 && idx < mesh._triangles.Count && touchedSet.Add(idx)) { touchedList.Add(idx); }
        }

        void AssessAndEnqueueLeaf(
            int t,
            Span<(long Ix, long Iy)> cScratch,
            Span<Vec2> cPoly,
            Span<Vec2> cTmp,
            ref int evals,
            ref DataDependentTinMesh.Stage2StatsAccumulator acc)
        {
            if (!mesh.IsActive(t))
            {
                return;
            }

            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            if (tri.Kind != TextureDemandKind.Uncertified)
            {
                return;
            }

            TinStage2SubCellPolisher.AssessUncertifiedLeafSubCells(mesh, 
                t, index, absHeight, errorAllowanceMm, enableNarrowAFastPath,
                cScratch, cPoly, cTmp, ref evals, ref acc,
                out bool certified, out double certBoundMm, out double localAllow,
                out double worstMm, out double bestX, out double bestY);

            double obs = Math.Max(0.0, Math.Max(tri.ObservedResidualMm, worstMm));
            double finalBoundMm = Math.Max(certBoundMm, obs);
            if (certified && double.IsFinite(finalBoundMm) && obs <= localAllow && finalBoundMm <= localAllow)
            {
                mesh.MarkCertified(t, TextureDemandKind.LocalPolynomial, finalBoundMm, obs, -1);
                return;
            }

            // Persist the true-kernel witness before insertion so truncated/unsplit leaves never drop it.
            mesh.MarkUncertified(t, obs, Math.Max(tri.UnresolvedDemandMm, obs));
            if (worstMm > localAllow)
            {
                double ratio = worstMm / localAllow;
                pq.Enqueue(
                    new PolishCandidate(t, tri.V0, tri.V1, tri.V2, bestX, bestY, localAllow),
                    (-ratio, t));
            }
            else if (obs > localAllow)
            {
                // The 0.125-texel scan can miss the peak Stage-1 found, so an over-allowance leaf whose
                // scanned witness looks compliant is still splittable and must be polished; only a leaf
                // already below the geometric lower bound is a genuinely terminal obligation.
                TinSite b0 = mesh._vertices[tri.V0], b1 = mesh._vertices[tri.V1], b2 = mesh._vertices[tri.V2];
                double be0 = Math.Sqrt(((b1.X - b0.X) * (b1.X - b0.X)) + ((b1.Y - b0.Y) * (b1.Y - b0.Y)));
                double be1 = Math.Sqrt(((b2.X - b1.X) * (b2.X - b1.X)) + ((b2.Y - b1.Y) * (b2.Y - b1.Y)));
                double be2 = Math.Sqrt(((b0.X - b2.X) * (b0.X - b2.X)) + ((b0.Y - b2.Y) * (b0.Y - b2.Y)));
                if (Math.Max(be0, Math.Max(be1, be2)) > Math.Sqrt(minDist2) * 2.0 &&
                    Math.Abs(TinGeometryPredicatesAndStars.Orient2D(mesh, tri.V0, tri.V1, tri.V2)) > mesh._minCrossTexel * 16.0)
                {
                    pq.Enqueue(
                        new PolishCandidate(t, tri.V0, tri.V1, tri.V2,
                            worstMm > 0.0 ? bestX : (b0.X + b1.X + b2.X) / 3.0,
                            worstMm > 0.0 ? bestY : (b0.Y + b1.Y + b2.Y) / 3.0,
                            localAllow),
                        (-(obs / localAllow), t));
                }
                else
                {
                    unresolvedObligations[t] = localAllow;
                }
            }
        }

        bool HasActiveUnresolvedObligation()
        {
            foreach (KeyValuePair<int, double> kv in unresolvedObligations)
            {
                if (mesh.IsActive(kv.Key) && mesh._triangles[kv.Key].Kind == TextureDemandKind.Uncertified &&
                    mesh._triangles[kv.Key].ObservedResidualMm > kv.Value) { return true; }
            }

            return false;
        }

        statsAcc.RoundsExecuted++;
        int initialCount = mesh._triangles.Count;
        for (int t = 0; t < initialCount; t++) { AssessAndEnqueueLeaf(t, cellScratch, clippedPoly, clipTmp, ref sampleEvaluations, ref statsAcc); }

        bool hitTriangleLimit = false, hitOperationLimit = false;

        while (pq.TryDequeue(out PolishCandidate cand, out _))
        {
            int t = cand.TriIndex;
            if (!mesh.IsActive(t)) { continue; }

            DataDependentTinMesh.TriNode tri = mesh._triangles[t];
            if (tri.Kind != TextureDemandKind.Uncertified ||
                tri.V0 != cand.V0 || tri.V1 != cand.V1 || tri.V2 != cand.V2)
            {
                continue;
            }

            if (mesh._activeTriangles + 4 > maxOutputTriangles)
            {
                hitTriangleLimit = true;
                break;
            }

            if (residualRefinementOps >= maxResidualRefinementOps || polishInserts >= polishBudget)
            {
                hitOperationLimit = true;
                break;
            }

            int trianglesBefore = mesh._triangles.Count;
            cavityTris.Clear();
            touchedList.Clear();
            touchedSet.Clear();
            bool inserted = TinStage2SubCellPolisher.TryInsertPolishWitnessSite(mesh, 
                t, cand.BestX, cand.BestY, minDist2, minAltStop, cavityTris, ref sampleEvaluations);
            if (!inserted)
            {
                unresolvedObligations[t] = cand.LocalAllow;
                continue;
            }

            polishInserts++;
            statsAcc.WitnessSitesInserted++;
            residualRefinementOps++;

            RecordTouched(t);
            for (int k = 0; k < cavityTris.Count; k++)
            {
                RecordTouched(cavityTris[k]);
            }

            for (int ni = trianglesBefore; ni < mesh._triangles.Count; ni++)
            {
                RecordTouched(ni);
            }

            for (int i = 0; i < touchedList.Count; i++)
            {
                int ti = touchedList[i];
                unresolvedObligations.Remove(ti);
                TinSiteInsertionAndFlips.FinalizeTinLeaf(mesh, ti, absHeight, errorAllowanceMm, ref sampleEvaluations);
                AssessAndEnqueueLeaf(ti, cellScratch, clippedPoly, clipTmp, ref sampleEvaluations, ref statsAcc);
            }
        }

        if (HasActiveUnresolvedObligation())
        {
            stopReason = (stopReason & ~TinStopReason.QueueDrained) | TinStopReason.NoAdmissibleSite;
        }

        if (hitTriangleLimit)
        {
            stopReason = (stopReason & ~TinStopReason.QueueDrained) | TinStopReason.TriangleLimit;
        }

        if (hitOperationLimit)
        {
            stopReason = (stopReason & ~TinStopReason.QueueDrained) | TinStopReason.OperationLimit;
        }
    }
}
