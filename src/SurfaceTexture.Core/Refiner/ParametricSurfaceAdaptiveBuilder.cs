using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>A point-normal sample of a regular smooth parametric surface at one <c>(u, v)</c> parameter.</summary>
internal readonly record struct ParametricSurfaceSample(
    double Px, double Py, double Pz, double Nx, double Ny, double Nz, bool Valid);

/// <summary>
/// Coupled adaptive mesh over a regular smooth surface, publishing the measured 3D vector residual, whether
/// sub-triangle texture demand went unresolved, and whether triangle or pass limits stopped refinement.
/// </summary>
internal sealed record ParametricSurfaceMesh(
    IReadOnlyList<(double Px, double Py, double Pz, double U, double V)> Vertices,
    IReadOnlyList<(int A, int B, int C)> Triangles,
    double MaxMeasuredVectorError,
    bool HasUnresolvedDemandHint,
    bool BudgetLimited,
    int RefinementSplits,
    bool PassLimitReached = false,
    int RefinementPasses = 0);

/// <summary>
/// Coupled demand refinement for a regular, untrimmed, smooth parametric surface. Starts from a budget-legal,
/// physical-aspect-matched quad grid split along each quad's shorter 3D base diagonal, then runs conforming
/// Rivara longest-edge bisection driven by the true 3D vector error <c>e(q) = ||Phi(q) - sum_i w_i X_i||</c>
/// plus a zero-copy 10-sample sub-triangle texture demand probe.
/// </summary>
internal static class ParametricSurfaceAdaptiveBuilder
{
    /// <summary>Evaluates the base surface point and unit normal at <c>(u, v)</c>.</summary>
    internal delegate ParametricSurfaceSample SurfaceEvaluator(double u, double v);

    /// <summary>Evaluates the signed displacement magnitude along the surface normal at an evaluated sample.</summary>
    internal delegate bool DisplacementEvaluator(in ParametricSurfaceSample sample, out double displacementMm);

    /// <summary>Zero-copy per-triangle texture demand probe over the 10 already-evaluated surface samples.</summary>
    internal delegate bool SubTriangleDemandProbe(
        ReadOnlySpan<ParametricSurfaceSample> evaluatedSamples, double baseChordDeviationMm, double baseLongestEdgeMm, double sampledVectorErrorMm, out double requiredAllowanceMm);

    internal static bool TryBuild(
        SurfaceEvaluator surface, DisplacementEvaluator displacement,
        double errorAllowanceMm, int maxOutputTriangles, out ParametricSurfaceMesh? result,
        int initialQuads = 8, double? maxEdgeLengthMm = null,
        SubTriangleDemandProbe? demandProbe = null, int maxRefinementPasses = 40)
    {
        result = null;
        if (surface is null || displacement is null ||
            !double.IsFinite(errorAllowanceMm) || !(errorAllowanceMm > 0.0) ||
            initialQuads < 1 || !(maxRefinementPasses > 0) ||
            maxOutputTriangles < WholeItemBudgetMath.MinTrianglesPerFace ||
            (maxEdgeLengthMm is double cap && !(double.IsFinite(cap) && cap > 0.0)))
        {
            return false;
        }

        // Coarse 3x3 probe on {0, 0.5, 1}^2 estimates physical arc lengths (lu, lv) and caches those 9 samples
        // so an even initial grid reuses them with zero extra SurfaceEvaluator invocations.
        var coarseCache = new ParametricSurfaceSample[9];
        for (int j = 0; j < 3; j++)
            for (int i = 0; i < 3; i++)
                coarseCache[(j * 3) + i] = surface(0.5 * i, 0.5 * j);

        EstimatePhysicalSpans(coarseCache, out double lu, out double lv);
        SelectInitialGrid(initialQuads, maxOutputTriangles, lu, lv, out int qu, out int qv);

        int initVertCap = (qu + 1) * (qv + 1), initTriCap = 2 * qu * qv, cols = qu + 1;
        var vertices = new List<(double Px, double Py, double Pz, double U, double V)>(initVertCap);
        var uvOfVertex = new List<(double U, double V)>(initVertCap);
        var sampleOfVertex = new List<ParametricSurfaceSample>(initVertCap);
        var triangles = new List<(int A, int B, int C)>(initTriCap);
        var converged = new List<bool>(initTriCap);
        var triError = new List<double>(initTriCap);
        var triDemandMissed = new List<bool>(initTriCap);

        for (int j = 0; j <= qv; j++)
        {
            double v = j / (double)qv;
            for (int i = 0; i <= qu; i++)
            {
                if (!TryAddVertex(vertices, uvOfVertex, sampleOfVertex, coarseCache, surface, displacement, i / (double)qu, v))
                    return false;
            }
        }

        for (int j = 0; j < qv; j++)
        {
            for (int i = 0; i < qu; i++)
            {
                int v00 = (j * cols) + i, v10 = v00 + 1, v01 = v00 + cols, v11 = v01 + 1;
                if (BaseDistance(sampleOfVertex[v00], sampleOfVertex[v11]) <= BaseDistance(sampleOfVertex[v10], sampleOfVertex[v01]))
                    AddPair(triangles, converged, triError, triDemandMissed, (v00, v10, v11), (v00, v11, v01));
                else
                    AddPair(triangles, converged, triError, triDemandMissed, (v00, v10, v01), (v10, v11, v01));
            }
        }

        double maxError = 0.0;
        bool unresolvedDemand = false, budgetLimited = false, passLimitReached = false, convergedAll = false;
        int splits = 0, refinementPasses = 0;

        for (int pass = 0; pass < maxRefinementPasses; pass++)
        {
            maxError = 0.0;
            bool passDemandMissed = false;
            var markedEdges = new HashSet<(int, int)>();
            var candidates = new List<(int TriIndex, double Priority, double EdgeLen)>();

            for (int triangleIndex = 0; triangleIndex < triangles.Count; triangleIndex++)
            {
                (int A, int B, int C) triangle = triangles[triangleIndex];
                double error, requiredMm = 0.0;
                bool demandMissed = false;
                if (converged[triangleIndex])
                {
                    error = triError[triangleIndex];
                }
                else if (!TryMeasureTriangleError(
                    vertices, uvOfVertex, sampleOfVertex, coarseCache, triangle, surface, displacement,
                    errorAllowanceMm, demandProbe, out error, out demandMissed, out requiredMm))
                {
                    return false;
                }

                if (demandMissed) passDemandMissed = true;
                if (double.IsFinite(error) && error > maxError) maxError = error;
                triError[triangleIndex] = error;
                triDemandMissed[triangleIndex] = demandMissed;

                bool overTolerance = !double.IsFinite(error) || error > errorAllowanceMm || demandMissed;
                double dispLongest = maxEdgeLengthMm.HasValue || overTolerance ? LongestEdgeLength(vertices, triangle) : 0.0;
                bool overEdgeCap = maxEdgeLengthMm is double capMm && dispLongest > capMm;
                if (!overTolerance && !overEdgeCap)
                {
                    converged[triangleIndex] = true;
                    continue;
                }

                converged[triangleIndex] = false;
                markedEdges.Add(LongestEdge(sampleOfVertex, triangle));
                double priority = Math.Max(double.IsFinite(error) ? error : double.PositiveInfinity, demandMissed ? requiredMm : 0.0);
                candidates.Add((triangleIndex, priority, dispLongest));
            }

            if (markedEdges.Count == 0)
            {
                convergedAll = true;
                unresolvedDemand = passDemandMissed;
                break;
            }

            // Build pass edge adjacency (degree 2 for interior edges, degree 1 for boundary edges).
            // Splitting any edge set E increases triangle count by exact sum_{e in E} deg(e).
            var edgeAdj = new Dictionary<(int, int), (int T0, int T1)>(triangles.Count * 2);
            var longestOfTri = new (int, int)[triangles.Count];
            for (int ti = 0; ti < triangles.Count; ti++)
            {
                (int A, int B, int C) tri = triangles[ti];
                longestOfTri[ti] = LongestEdge(sampleOfVertex, tri);
                RegisterEdge(edgeAdj, Ordered(tri.A, tri.B), ti);
                RegisterEdge(edgeAdj, Ordered(tri.B, tri.C), ti);
                RegisterEdge(edgeAdj, Ordered(tri.C, tri.A), ti);
            }

            var fullClosure = new HashSet<(int, int)>(markedEdges);
            var queue = new Queue<(int, int)>(markedEdges);
            int fullDeltaFaces = 0;
            while (queue.Count > 0)
            {
                (int t0, int t1) = edgeAdj[queue.Dequeue()];
                fullDeltaFaces += t1 >= 0 ? 2 : 1;
                if (fullClosure.Add(longestOfTri[t0])) queue.Enqueue(longestOfTri[t0]);
                if (t1 >= 0 && fullClosure.Add(longestOfTri[t1])) queue.Enqueue(longestOfTri[t1]);
            }

            HashSet<(int, int)> edgesToSplit;
            if (triangles.Count + fullDeltaFaces <= maxOutputTriangles)
            {
                edgesToSplit = fullClosure;
            }
            else
            {
                budgetLimited = true;
                candidates.Sort(static (x, y) =>
                {
                    int cmp = y.Priority.CompareTo(x.Priority);
                    if (cmp != 0) return cmp;
                    cmp = y.EdgeLen.CompareTo(x.EdgeLen);
                    return cmp != 0 ? cmp : x.TriIndex.CompareTo(y.TriIndex);
                });
                edgesToSplit = BuildGreedyPartialClosure(candidates, longestOfTri, edgeAdj, triangles.Count, maxOutputTriangles);
                if (edgesToSplit.Count == 0) break;
            }

            var midpointOf = new Dictionary<(int, int), int>(edgesToSplit.Count);
            foreach ((int edgeA, int edgeB) in edgesToSplit)
            {
                (double U, double V) a = uvOfVertex[edgeA], b = uvOfVertex[edgeB];
                if (!TryAddVertex(vertices, uvOfVertex, sampleOfVertex, coarseCache, surface, displacement,
                        0.5 * (a.U + b.U), 0.5 * (a.V + b.V)))
                    return false;
                midpointOf[(edgeA, edgeB)] = vertices.Count - 1;
                splits++;
            }

            triangles = RebuildConforming(
                triangles, midpointOf, longestOfTri, converged, triError, triDemandMissed,
                out converged, out triError, out triDemandMissed);
            refinementPasses++;
            if (budgetLimited) break;
        }

        if (!convergedAll)
        {
            if (!budgetLimited) { budgetLimited = true; passLimitReached = true; }

            maxError = 0.0;
            unresolvedDemand = false;
            for (int i = 0; i < triangles.Count; i++)
            {
                double error = triError[i];
                bool demandMissed = triDemandMissed[i];
                if (double.IsNaN(error) &&
                    !TryMeasureTriangleError(
                        vertices, uvOfVertex, sampleOfVertex, coarseCache, triangles[i], surface, displacement,
                        errorAllowanceMm, demandProbe, out error, out demandMissed, out _))
                {
                    return false;
                }

                if (!double.IsFinite(error)) return false;
                if (error > maxError) maxError = error;
                if (demandMissed) unresolvedDemand = true;
            }
        }

        result = new ParametricSurfaceMesh(
            vertices, triangles, maxError, unresolvedDemand, budgetLimited, splits, passLimitReached, refinementPasses);
        return triangles.Count > 0 && vertices.Count > 0;
    }

    private static void EstimatePhysicalSpans(ParametricSurfaceSample[] coarse, out double lu, out double lv)
    {
        double luSegSum = 0.0, lvSegSum = 0.0;
        int luSegCount = 0, lvSegCount = 0;
        for (int j = 0; j < 3; j++)
        {
            for (int i = 0; i < 2; i++)
            {
                ParametricSurfaceSample a = coarse[(j * 3) + i], b = coarse[(j * 3) + i + 1];
                if (!IsValidSample(a) || !IsValidSample(b)) continue;
                luSegSum += 2.0 * BaseDistance(a, b);
                luSegCount++;
            }
        }

        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 2; j++)
            {
                ParametricSurfaceSample a = coarse[(j * 3) + i], b = coarse[((j + 1) * 3) + i];
                if (!IsValidSample(a) || !IsValidSample(b)) continue;
                lvSegSum += 2.0 * BaseDistance(a, b);
                lvSegCount++;
            }
        }

        lu = luSegCount > 0 ? luSegSum / luSegCount : 1.0;
        lv = lvSegCount > 0 ? lvSegSum / lvSegCount : 1.0;
    }

    private static void SelectInitialGrid(
        int initialQuads, int maxOutputTriangles, double lu, double lv, out int qu, out int qv)
    {
        int maxQuads = (int)Math.Max(1L, Math.Min((long)initialQuads * initialQuads, maxOutputTriangles / 2));
        double rho = lu > 1e-12 && lv > 1e-12 ? lu / lv : 1.0;
        if ((long)maxOutputTriangles >= 2L * initialQuads * initialQuads && rho >= (1.0 / 1.35) && rho <= 1.35)
        {
            qu = initialQuads;
            qv = initialQuads;
            return;
        }

        double rhoClamped = Math.Clamp(rho, 1.0 / 64.0, 64.0);
        int bestU = 1, bestV = 1;
        double bestCost = double.PositiveInfinity;
        for (int cu = 1; cu <= maxQuads; cu++)
        {
            int maxCv = maxQuads / cu;
            int cvFloor = Math.Clamp((int)Math.Floor(cu / rhoClamped), 1, maxCv);
            int cvCeil = Math.Clamp((int)Math.Ceiling(cu / rhoClamped), 1, maxCv);
            EvaluateGridCandidate(cu, cvFloor, maxQuads, rhoClamped, ref bestU, ref bestV, ref bestCost);
            if (cvCeil != cvFloor) EvaluateGridCandidate(cu, cvCeil, maxQuads, rhoClamped, ref bestU, ref bestV, ref bestCost);
        }

        qu = bestU;
        qv = bestV;
    }

    private static void EvaluateGridCandidate(
        int cu, int cv, int maxQuads, double rhoClamped, ref int bestU, ref int bestV, ref double bestCost)
    {
        double cost = Math.Abs(Math.Log((cu / (double)cv) / rhoClamped)) + (0.35 * Math.Log(maxQuads / (double)(cu * cv)));
        if (cost >= bestCost) return;
        bestCost = cost;
        bestU = cu;
        bestV = cv;
    }

    private static HashSet<(int, int)> BuildGreedyPartialClosure(
        List<(int TriIndex, double Priority, double EdgeLen)> sortedCandidates, (int, int)[] longestOfTri,
        Dictionary<(int, int), (int T0, int T1)> edgeAdj, int baseTriangles, int maxOutputTriangles)
    {
        var admittedEdges = new HashSet<(int, int)>();
        var chain = new HashSet<(int, int)>();
        var chainQueue = new Queue<(int, int)>();
        int admittedDelta = 0;

        foreach ((int triIndex, _, _) in sortedCandidates)
        {
            (int, int) seed = longestOfTri[triIndex];
            if (admittedEdges.Contains(seed)) continue;

            chain.Clear();
            chainQueue.Clear();
            chain.Add(seed);
            chainQueue.Enqueue(seed);
            int chainDelta = 0;
            bool fits = true;
            while (chainQueue.Count > 0)
            {
                (int t0, int t1) = edgeAdj[chainQueue.Dequeue()];
                chainDelta += t1 >= 0 ? 2 : 1;
                if (baseTriangles + admittedDelta + chainDelta > maxOutputTriangles)
                {
                    fits = false;
                    break;
                }

                (int, int) le0 = longestOfTri[t0];
                if (!admittedEdges.Contains(le0) && chain.Add(le0)) chainQueue.Enqueue(le0);
                if (t1 >= 0 && !admittedEdges.Contains(longestOfTri[t1]) && chain.Add(longestOfTri[t1]))
                    chainQueue.Enqueue(longestOfTri[t1]);
            }

            if (!fits) continue;
            foreach ((int, int) edge in chain) admittedEdges.Add(edge);
            admittedDelta += chainDelta;
        }

        return admittedEdges;
    }

    private static ParametricSurfaceSample EvaluateCached(
        SurfaceEvaluator surface, ParametricSurfaceSample[] coarseCache, double u, double v)
    {
        int iu = u == 0.0 ? 0 : (u == 0.5 ? 1 : (u == 1.0 ? 2 : -1));
        int iv = v == 0.0 ? 0 : (v == 0.5 ? 1 : (v == 1.0 ? 2 : -1));
        return iu >= 0 && iv >= 0 ? coarseCache[(iv * 3) + iu] : surface(u, v);
    }

    private static bool IsValidSample(in ParametricSurfaceSample s) =>
        s.Valid &&
        double.IsFinite(s.Px) && double.IsFinite(s.Py) && double.IsFinite(s.Pz) &&
        double.IsFinite(s.Nx) && double.IsFinite(s.Ny) && double.IsFinite(s.Nz);

    private static bool TryAddVertex(
        List<(double Px, double Py, double Pz, double U, double V)> vertices, List<(double U, double V)> uvOfVertex,
        List<ParametricSurfaceSample> sampleOfVertex, ParametricSurfaceSample[] coarseCache,
        SurfaceEvaluator surface, DisplacementEvaluator displacement, double u, double v)
    {
        ParametricSurfaceSample sample = EvaluateCached(surface, coarseCache, u, v);
        if (!IsValidSample(sample) || !displacement(in sample, out double d) || !double.IsFinite(d)) return false;

        double px = sample.Px + (sample.Nx * d), py = sample.Py + (sample.Ny * d), pz = sample.Pz + (sample.Nz * d);
        if (!double.IsFinite(px) || !double.IsFinite(py) || !double.IsFinite(pz)) return false;

        vertices.Add((px, py, pz, u, v));
        uvOfVertex.Add((u, v));
        sampleOfVertex.Add(sample);
        return true;
    }

    private static bool TryMeasureTriangleError(
        List<(double Px, double Py, double Pz, double U, double V)> vertices, List<(double U, double V)> uvOfVertex,
        List<ParametricSurfaceSample> sampleOfVertex, ParametricSurfaceSample[] coarseCache,
        (int A, int B, int C) triangle, SurfaceEvaluator surface, DisplacementEvaluator displacement,
        double errorAllowanceMm, SubTriangleDemandProbe? demandProbe,
        out double errorMm, out bool demandMissed, out double requiredMm)
    {
        errorMm = 0.0;
        demandMissed = false;
        requiredMm = 0.0;

        (double U, double V) a = uvOfVertex[triangle.A], b = uvOfVertex[triangle.B], c = uvOfVertex[triangle.C];
        (double U, double V) na = NearCorner(a, b, c, 0), nb = NearCorner(a, b, c, 1), nc = NearCorner(a, b, c, 2);

        Span<(double U, double V, double W0, double W1, double W2)> probes = stackalloc (double, double, double, double, double)[7]
        {
            (na.U, na.V, 2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0),
            (nb.U, nb.V, 1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0),
            (nc.U, nc.V, 1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0),
            (0.5 * (a.U + b.U), 0.5 * (a.V + b.V), 0.5, 0.5, 0.0),
            (0.5 * (b.U + c.U), 0.5 * (b.V + c.V), 0.0, 0.5, 0.5),
            (0.5 * (c.U + a.U), 0.5 * (c.V + a.V), 0.5, 0.0, 0.5),
            ((a.U + b.U + c.U) / 3.0, (a.V + b.V + c.V) / 3.0, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0),
        };

        ParametricSurfaceSample sa = sampleOfVertex[triangle.A], sb = sampleOfVertex[triangle.B], sc = sampleOfVertex[triangle.C];
        Span<ParametricSurfaceSample> samples = stackalloc ParametricSurfaceSample[10];
        samples[0] = sa;
        samples[1] = sb;
        samples[2] = sc;

        var va = vertices[triangle.A];
        var vb = vertices[triangle.B];
        var vc = vertices[triangle.C];

        double worst = 0.0, maxBaseChordDev = 0.0;
        for (int i = 0; i < probes.Length; i++)
        {
            (double u, double v, double w0, double w1, double w2) = probes[i];
            ParametricSurfaceSample s = EvaluateCached(surface, coarseCache, u, v);
            if (!IsValidSample(s) || !displacement(in s, out double d) || !double.IsFinite(d)) return false;

            double ex = s.Px + (s.Nx * d), ey = s.Py + (s.Ny * d), ez = s.Pz + (s.Nz * d);
            if (!double.IsFinite(ex) || !double.IsFinite(ey) || !double.IsFinite(ez)) return false;

            samples[3 + i] = s;
            double dx = ex - ((w0 * va.Px) + (w1 * vb.Px) + (w2 * vc.Px));
            double dy = ey - ((w0 * va.Py) + (w1 * vb.Py) + (w2 * vc.Py));
            double dz = ez - ((w0 * va.Pz) + (w1 * vb.Pz) + (w2 * vc.Pz));
            double e = Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
            if (e > worst) worst = e;

            double bdx = s.Px - ((w0 * sa.Px) + (w1 * sb.Px) + (w2 * sc.Px));
            double bdy = s.Py - ((w0 * sa.Py) + (w1 * sb.Py) + (w2 * sc.Py));
            double bdz = s.Pz - ((w0 * sa.Pz) + (w1 * sb.Pz) + (w2 * sc.Pz));
            double baseDev = Math.Sqrt((bdx * bdx) + (bdy * bdy) + (bdz * bdz));
            if (baseDev > maxBaseChordDev) maxBaseChordDev = baseDev;
        }

        if (worst <= errorAllowanceMm && demandProbe is not null)
        {
            double baseLongest = Math.Max(BaseDistance(sa, sb), Math.Max(BaseDistance(sb, sc), BaseDistance(sc, sa)));
            if (demandProbe(samples, maxBaseChordDev, baseLongest, worst, out double req) &&
                double.IsFinite(req) && req > errorAllowanceMm)
            {
                demandMissed = true;
                requiredMm = req;
            }
        }

        errorMm = worst;
        return true;
    }

    private static List<(int A, int B, int C)> RebuildConforming(
        List<(int A, int B, int C)> triangles, Dictionary<(int, int), int> midpointOf, (int, int)[] longestOfTri,
        List<bool> previousConverged, List<double> previousError, List<bool> previousDemandMissed,
        out List<bool> rebuiltConverged, out List<double> rebuiltError, out List<bool> rebuiltDemandMissed)
    {
        int nextCap = triangles.Count + (midpointOf.Count * 2);
        var rebuilt = new List<(int A, int B, int C)>(nextCap);
        rebuiltConverged = new List<bool>(nextCap);
        rebuiltError = new List<double>(nextCap);
        rebuiltDemandMissed = new List<bool>(nextCap);

        for (int ti = 0; ti < triangles.Count; ti++)
        {
            (int A, int B, int C) orig = triangles[ti];
            (int, int) longest = longestOfTri[ti];
            (int A, int B, int C) tri = longest == Ordered(orig.B, orig.C)
                ? (orig.B, orig.C, orig.A)
                : (longest == Ordered(orig.C, orig.A) ? (orig.C, orig.A, orig.B) : orig);

            int mab = Lookup(midpointOf, tri.A, tri.B);
            int mbc = Lookup(midpointOf, tri.B, tri.C);
            int mca = Lookup(midpointOf, tri.C, tri.A);
            int marked = (mab >= 0 ? 1 : 0) + (mbc >= 0 ? 1 : 0) + (mca >= 0 ? 1 : 0);

            switch (marked)
            {
                case 0:
                    rebuilt.Add(tri);
                    rebuiltConverged.Add(previousConverged[ti]);
                    rebuiltError.Add(previousError[ti]);
                    rebuiltDemandMissed.Add(previousDemandMissed[ti]);
                    break;
                case 1 when mab >= 0:
                    AddPair(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, (tri.A, mab, tri.C), (mab, tri.B, tri.C));
                    break;
                case 1 when mbc >= 0:
                    AddPair(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, (tri.B, mbc, tri.A), (mbc, tri.C, tri.A));
                    break;
                case 1:
                    AddPair(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, (tri.C, mca, tri.B), (mca, tri.A, tri.B));
                    break;
                case 2 when mbc >= 0:
                    AddPair(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, (tri.A, mab, tri.C), (mab, tri.B, mbc));
                    AddChild(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, (mab, mbc, tri.C));
                    break;
                case 2:
                    AddPair(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, (mab, tri.B, tri.C), (tri.A, mab, mca));
                    AddChild(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, (mab, tri.C, mca));
                    break;
                default:
                    AddPair(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, (tri.A, mab, mca), (mab, tri.B, mbc));
                    AddPair(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, (mca, mbc, tri.C), (mab, mbc, mca));
                    break;
            }
        }

        return rebuilt;
    }

    private static void AddPair(
        List<(int A, int B, int C)> rebuilt, List<bool> rebuiltConverged,
        List<double> rebuiltError, List<bool> rebuiltDemandMissed,
        (int A, int B, int C) first, (int A, int B, int C) second)
    {
        AddChild(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, first);
        AddChild(rebuilt, rebuiltConverged, rebuiltError, rebuiltDemandMissed, second);
    }

    private static void AddChild(
        List<(int A, int B, int C)> rebuilt, List<bool> rebuiltConverged,
        List<double> rebuiltError, List<bool> rebuiltDemandMissed, (int A, int B, int C) child)
    {
        rebuilt.Add(child);
        rebuiltConverged.Add(false);
        rebuiltError.Add(double.NaN);
        rebuiltDemandMissed.Add(false);
    }

    private static void RegisterEdge(Dictionary<(int, int), (int T0, int T1)> edgeAdj, (int, int) edge, int triIndex) =>
        edgeAdj[edge] = edgeAdj.TryGetValue(edge, out (int T0, int T1) adj) ? (adj.T0, triIndex) : (triIndex, -1);

    private static int Lookup(Dictionary<(int, int), int> midpointOf, int a, int b) =>
        midpointOf.TryGetValue(Ordered(a, b), out int mid) ? mid : -1;

    private static (int, int) Ordered(int a, int b) => a < b ? (a, b) : (b, a);

    private static double BaseDistance(in ParametricSurfaceSample a, in ParametricSurfaceSample b)
    {
        double dx = a.Px - b.Px, dy = a.Py - b.Py, dz = a.Pz - b.Pz;
        return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
    }

    private static (double U, double V) NearCorner(
        (double U, double V) a, (double U, double V) b, (double U, double V) c, int corner)
    {
        (double U, double V) c0 = corner switch { 0 => a, 1 => b, _ => c };
        (double U, double V) mid = corner switch
        {
            0 => (0.5 * (b.U + c.U), 0.5 * (b.V + c.V)),
            1 => (0.5 * (c.U + a.U), 0.5 * (c.V + a.V)),
            _ => (0.5 * (a.U + b.U), 0.5 * (a.V + b.V)),
        };
        return ((2.0 / 3.0 * c0.U) + (1.0 / 3.0 * mid.U), (2.0 / 3.0 * c0.V) + (1.0 / 3.0 * mid.V));
    }

    private static (int, int) LongestEdge(List<ParametricSurfaceSample> samples, (int A, int B, int C) tri)
    {
        double ab = BaseDistance(samples[tri.A], samples[tri.B]);
        double bc = BaseDistance(samples[tri.B], samples[tri.C]);
        double ca = BaseDistance(samples[tri.C], samples[tri.A]);
        return ab >= bc && ab >= ca ? Ordered(tri.A, tri.B) : (bc >= ca ? Ordered(tri.B, tri.C) : Ordered(tri.C, tri.A));
    }

    private static double LongestEdgeLength(
        List<(double Px, double Py, double Pz, double U, double V)> vertices, (int A, int B, int C) tri) =>
        Math.Max(Distance(vertices[tri.A], vertices[tri.B]),
            Math.Max(Distance(vertices[tri.B], vertices[tri.C]), Distance(vertices[tri.C], vertices[tri.A])));

    private static double Distance(
        (double Px, double Py, double Pz, double U, double V) a, (double Px, double Py, double Pz, double U, double V) b)
    {
        double dx = a.Px - b.Px, dy = a.Py - b.Py, dz = a.Pz - b.Pz;
        return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
    }
}
