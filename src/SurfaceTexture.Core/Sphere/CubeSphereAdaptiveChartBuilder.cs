using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Pure Core S1a/S1b/S1c adaptive CubeSphere chart builder driven directly by real 3D vector error
/// <c>e(q) = ||Phi(q) - sum_i w_i X_i||</c> (Doc 53 §8, Doc 54 §2 &amp; §7). Uses Rivara longest-edge
/// propagation path (LEPP) terminal-edge bisection, gnomonic <c>(u = tan alpha, v = tan beta)</c>
/// triangle interpolation so great-circle edges remain exact straight segments, a 7-point stencil
/// paired with an optional local texture-demand hook that separates measured witnesses from hints,
/// lightweight position/normal fast path (zero <c>Math.Atan</c>/eigenvalue overhead), exact
/// positive-radial domain validation (<c>R + D &gt; 0</c>), and unified single-pass optional
/// post-displacement 3D <c>maxEdgeLength</c> control (Doc 54 §4). Zero Rhino dependency; no M0 layer.
/// </summary>
internal static class CubeSphereAdaptiveChartBuilder
{
    private struct VertexFaceBindings
    {
        private byte _count;
        private CubeSphereFace _f0, _f1, _f2;
        private double _a0, _b0, _a1, _b1, _a2, _b2;

        internal int Count => _count;

        internal void Add(CubeSphereFace face, double alpha, double beta)
        {
            if (_count == 0)
            {
                _f0 = face; _a0 = alpha; _b0 = beta; _count = 1;
            }
            else if (_count == 1)
            {
                _f1 = face; _a1 = alpha; _b1 = beta; _count = 2;
            }
            else if (_count == 2)
            {
                _f2 = face; _a2 = alpha; _b2 = beta; _count = 3;
            }
        }

        internal bool TryGet(CubeSphereFace face, out (double Alpha, double Beta) coords)
        {
            if (_count >= 1 && _f0 == face) { coords = (_a0, _b0); return true; }
            if (_count >= 2 && _f1 == face) { coords = (_a1, _b1); return true; }
            if (_count >= 3 && _f2 == face) { coords = (_a2, _b2); return true; }
            coords = default;
            return false;
        }
    }

    /// <summary>
    /// Builds a complete closed, outward-oriented, watertight 6-chart CubeSphere mesh (S1c / S-01)
    /// driven directly by real 3D vector error <c>e(q) = ||Phi(q) - sum_i w_i X_i||</c> via Rivara
    /// LEPP terminal-edge bisection and gnomonic <c>(u, v)</c> triangle interpolation.
    /// </summary>
    internal static bool TryBuildClosedSixChartSphere(
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSphereSample, double> displacementEvaluator,
        double vectorErrorTolerance,
        int maxTriangles,
        out CubeSphereClosedMesh? result,
        CubeSphereTriangleDemandEvaluator? demandEvaluator = null) =>
        TryBuildClosedSixChartSphereCore(
            center,
            radius,
            displacementEvaluator,
            fastPositionNormalEvaluator: null,
            vectorErrorTolerance,
            maxEdgeLength: null,
            maxTriangles,
            out result,
            demandEvaluator);

    /// <summary>
    /// Builds a complete closed, outward-oriented, watertight 6-chart CubeSphere mesh (S-03, Doc 54 §4)
    /// driven jointly by real 3D vector error and an optional post-displacement 3D
    /// <paramref name="maxEdgeLength"/> limit in a single unified Rivara LEPP terminal-edge bisection pass.
    /// </summary>
    internal static bool TryBuildClosedSixChartSphere(
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSphereSample, double> displacementEvaluator,
        double vectorErrorTolerance,
        double? maxEdgeLength,
        int maxTriangles,
        out CubeSphereClosedMesh? result,
        CubeSphereTriangleDemandEvaluator? demandEvaluator = null) =>
        TryBuildClosedSixChartSphereCore(
            center,
            radius,
            displacementEvaluator,
            fastPositionNormalEvaluator: null,
            vectorErrorTolerance,
            maxEdgeLength,
            maxTriangles,
            out result,
            demandEvaluator);

    /// <summary>
    /// Lightweight overload of <c>TryBuildClosedSixChartSphere</c> for displacement fields that depend
    /// only on <c>(Position, UnitNormal)</c> (such as Triplanar spatial projection), avoiding
    /// <c>Math.Atan</c>, chart derivatives, and eigenvalue computation across all 7 stencil evaluations
    /// per triangle (Doc 54 §7.2).
    /// </summary>
    internal static bool TryBuildClosedSixChartSphere(
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSpherePoint3, CubeSpherePoint3, double> positionNormalDisplacementEvaluator,
        double vectorErrorTolerance,
        int maxTriangles,
        out CubeSphereClosedMesh? result,
        CubeSphereTriangleDemandEvaluator? demandEvaluator = null) =>
        TryBuildClosedSixChartSphereCore(
            center,
            radius,
            fullSampleEvaluator: null,
            fastPositionNormalEvaluator: positionNormalDisplacementEvaluator,
            vectorErrorTolerance,
            maxEdgeLength: null,
            maxTriangles,
            out result,
            demandEvaluator);

    /// <summary>
    /// Lightweight <c>(Position, UnitNormal)</c> overload of <c>TryBuildClosedSixChartSphere</c> with
    /// unified single-pass optional post-displacement 3D <paramref name="maxEdgeLength"/> control
    /// (S-03, Doc 54 §4).
    /// </summary>
    internal static bool TryBuildClosedSixChartSphere(
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSpherePoint3, CubeSpherePoint3, double> positionNormalDisplacementEvaluator,
        double vectorErrorTolerance,
        double? maxEdgeLength,
        int maxTriangles,
        out CubeSphereClosedMesh? result,
        CubeSphereTriangleDemandEvaluator? demandEvaluator = null) =>
        TryBuildClosedSixChartSphereCore(
            center,
            radius,
            fullSampleEvaluator: null,
            fastPositionNormalEvaluator: positionNormalDisplacementEvaluator,
            vectorErrorTolerance,
            maxEdgeLength,
            maxTriangles,
            out result,
            demandEvaluator);

    private static bool TryBuildClosedSixChartSphereCore(
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSphereSample, double>? fullSampleEvaluator,
        Func<CubeSpherePoint3, CubeSpherePoint3, double>? fastPositionNormalEvaluator,
        double vectorErrorTolerance,
        double? maxEdgeLength,
        int maxTriangles,
        out CubeSphereClosedMesh? result,
        CubeSphereTriangleDemandEvaluator? demandEvaluator)
    {
        result = null;
        if (!center.IsFinite || !double.IsFinite(radius) || !(radius > 0.0) ||
            (fullSampleEvaluator is null && fastPositionNormalEvaluator is null) ||
            !double.IsFinite(vectorErrorTolerance) || !(vectorErrorTolerance > 0.0) ||
            (maxEdgeLength is double reqCheck && (!double.IsFinite(reqCheck) || !(reqCheck > 0.0))) ||
            maxTriangles < 12)
        {
            return false;
        }

        double maxEdgeSqLimit = maxEdgeLength is double reqEdge ? reqEdge * reqEdge : double.PositiveInfinity;
        const double lim = CubeSphereChart.MaxAbsAngle;
        var posList = new List<CubeSpherePoint3>(256);
        // Trace longest edges on the source sphere, where the charts are conforming.
        var sourceDirections = new List<CubeSpherePoint3>(256);
        var bindings = new List<VertexFaceBindings>(256);

        // 1. Seed all 8 shared cube corners once, binding each to its 3 adjacent CubeSphere faces.
        for (int cid = 0; cid < CubeSphereChart.SharedCornerUnitDirections.Length; cid++)
        {
            if (!CubeSphereChart.TryProjectCornerOntoAdjacentFaces(cid, out (CubeSphereFace Face, double Alpha, double Beta)[] hits) ||
                hits.Length != 3 ||
                !CubeSphereLeppKernel.TryEvalDisplaced(hits[0].Face, hits[0].Alpha, hits[0].Beta, center, radius, fullSampleEvaluator, fastPositionNormalEvaluator, out CubeSpherePoint3 p))
            {
                return false;
            }

            var b = new VertexFaceBindings();
            b.Add(hits[0].Face, hits[0].Alpha, hits[0].Beta);
            b.Add(hits[1].Face, hits[1].Alpha, hits[1].Beta);
            b.Add(hits[2].Face, hits[2].Alpha, hits[2].Beta);
            posList.Add(p);
            sourceDirections.Add(CubeSphereChart.SharedCornerUnitDirections[cid]);
            bindings.Add(b);
        }

        // 2. Seed all 6 outward-oriented faces (12 initial triangles, 18 edges, 0 naked edges).
        var targets = new (double Alpha, double Beta)[]
        {
            (-lim, -lim),
            ( lim, -lim),
            ( lim,  lim),
            (-lim,  lim),
        };
        var tris = new List<(int A, int B, int C)>(512);
        var triFaces = new List<CubeSphereFace>(512);
        for (int f = 0; f < 6; f++)
        {
            var face = (CubeSphereFace)f;
            int c0 = -1, c1 = -1, c2 = -1, c3 = -1;
            for (int ti = 0; ti < 4; ti++)
            {
                int found = -1;
                for (int vi = 0; vi < 8; vi++)
                {
                    if (bindings[vi].TryGet(face, out (double Alpha, double Beta) coords) &&
                        Math.Abs(coords.Alpha - targets[ti].Alpha) <= CubeSphereLeppKernel.BoundaryAngleTol &&
                        Math.Abs(coords.Beta - targets[ti].Beta) <= CubeSphereLeppKernel.BoundaryAngleTol)
                    {
                        found = vi;
                        break;
                    }
                }

                if (found < 0)
                {
                    return false;
                }

                if (ti == 0) c0 = found;
                else if (ti == 1) c1 = found;
                else if (ti == 2) c2 = found;
                else c3 = found;
            }

            tris.Add((c0, c1, c2));
            triFaces.Add(face);
            tris.Add((c0, c2, c3));
            triFaces.Add(face);
        }

        var edgeToTris = new Dictionary<(int Lo, int Hi), (int T0, int T1)>(1024);
        for (int ti = 0; ti < tris.Count; ti++)
        {
            (int a, int b, int c) = tris[ti];
            CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, a, b, ti);
            CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, b, c, ti);
            CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, c, a, ti);
        }

        var heap = new PriorityQueue<int, double>();
        var triMeasured = new List<double>(512);
        var triScore = new List<double>(512);
        var triMaxEdgeSq = new List<double>(512);
        for (int ti = 0; ti < tris.Count; ti++)
        {
            if (!TryScoreClosedTriangle(ti, out double meas, out double score, out double maxEdgeSq))
            {
                return false;
            }

            triMeasured.Add(meas);
            triScore.Add(score);
            triMaxEdgeSq.Add(maxEdgeSq);
            if (NeedsRefine(score, maxEdgeSq))
            {
                heap.Enqueue(ti, ComputePriority(score, maxEdgeSq));
            }
        }

        var leppVisited = new HashSet<int>();
        bool budgetLimited = false;
        while (heap.Count > 0)
        {
            int ti = heap.Dequeue();
            if (!NeedsRefine(triScore[ti], triMaxEdgeSq[ti]))
            {
                continue;
            }

            if (!CubeSphereLeppKernel.TryTraceTerminalEdge(ti, tris, sourceDirections, edgeToTris, leppVisited, out int gLo, out int gHi, out (int T0, int T1) inc) ||
                inc.T0 < 0 || inc.T1 < 0)
            {
                return false;
            }

            if (tris.Count + 2 > maxTriangles)
            {
                budgetLimited = true;
                break;
            }

            CubeSphereFace f0 = triFaces[inc.T0];
            CubeSphereFace f1 = triFaces[inc.T1];
            if (!bindings[gLo].TryGet(f0, out (double Alpha, double Beta) pLo0) ||
                !bindings[gHi].TryGet(f0, out (double Alpha, double Beta) pHi0) ||
                !CubeSphereLeppKernel.TryComputeUnitNormalMidpoint(f0, pLo0, pHi0, out CubeSpherePoint3 midUnitN) ||
                !CubeSphereChart.TryProjectOntoFace(f0, midUnitN, out double a0, out double b0) ||
                !CubeSphereLeppKernel.TryEvalDisplaced(f0, a0, b0, center, radius, fullSampleEvaluator, fastPositionNormalEvaluator, out CubeSpherePoint3 midPos))
            {
                return false;
            }

            var newBind = new VertexFaceBindings();
            newBind.Add(f0, a0, b0);
            if (f1 != f0)
            {
                if (!CubeSphereChart.TryProjectOntoFace(f1, midUnitN, out double a1, out double b1))
                {
                    return false;
                }

                newBind.Add(f1, a1, b1);
            }

            int gMid = posList.Count;
            posList.Add(midPos);
            sourceDirections.Add(midUnitN);
            bindings.Add(newBind);
            edgeToTris.Remove((gLo, gHi));

            if (!CubeSphereLeppKernel.SplitTriangleAlongEdge(inc.T0, gLo, gHi, gMid, tris, edgeToTris, out int t0New) ||
                !CubeSphereLeppKernel.SplitTriangleAlongEdge(inc.T1, gLo, gHi, gMid, tris, edgeToTris, out int t1New))
            {
                return false;
            }

            triFaces.Add(f0);
            triFaces.Add(f1);
            triMeasured.Add(0.0);
            triMeasured.Add(0.0);
            triScore.Add(0.0);
            triScore.Add(0.0);
            triMaxEdgeSq.Add(0.0);
            triMaxEdgeSq.Add(0.0);

            if (!TryRescoreAndEnqueue(inc.T0) ||
                !TryRescoreAndEnqueue(t0New) ||
                !TryRescoreAndEnqueue(inc.T1) ||
                !TryRescoreAndEnqueue(t1New))
            {
                return false;
            }

            if (ti != inc.T0 && ti != inc.T1 && NeedsRefine(triScore[ti], triMaxEdgeSq[ti]))
            {
                heap.Enqueue(ti, ComputePriority(triScore[ti], triMaxEdgeSq[ti]));
            }
        }

        double maxMeasured = 0.0;
        double finalMaxEdgeSq = 0.0;
        bool unresolvedHint = false;
        var outChartParams = new ((double Alpha, double Beta) A, (double Alpha, double Beta) B, (double Alpha, double Beta) C)[tris.Count];
        for (int ti = 0; ti < tris.Count; ti++)
        {
            if (triMeasured[ti] > maxMeasured)
            {
                maxMeasured = triMeasured[ti];
            }

            if (triMaxEdgeSq[ti] > finalMaxEdgeSq)
            {
                finalMaxEdgeSq = triMaxEdgeSq[ti];
            }

            if (triScore[ti] > vectorErrorTolerance && triMeasured[ti] <= vectorErrorTolerance)
            {
                unresolvedHint = true;
            }

            CubeSphereFace face = triFaces[ti];
            (int a, int b, int c) = tris[ti];
            if (!bindings[a].TryGet(face, out (double Alpha, double Beta) pa) ||
                !bindings[b].TryGet(face, out (double Alpha, double Beta) pb) ||
                !bindings[c].TryGet(face, out (double Alpha, double Beta) pc))
            {
                return false;
            }

            outChartParams[ti] = (pa, pb, pc);
        }

        int seamVertCount = 0;
        for (int vi = 0; vi < bindings.Count; vi++)
        {
            if (bindings[vi].Count >= 2)
            {
                seamVertCount++;
            }
        }

        result = new CubeSphereClosedMesh(
            posList.ToArray(),
            tris.ToArray(),
            triFaces.ToArray(),
            outChartParams,
            seamVertCount,
            maxMeasured,
            Math.Sqrt(finalMaxEdgeSq),
            budgetLimited,
            unresolvedHint);
        return true;

        bool NeedsRefine(double score, double maxEdgeSq) =>
            score > vectorErrorTolerance || maxEdgeSq > maxEdgeSqLimit;

        // Orders refinement by the normalized ratio Math.Max(score / vectorErrorTolerance, max3DEdge / req)
        // scaled by the positive solve-constant vectorErrorTolerance so Auto (maxEdgeLength == null) and
        // Loose Manual (maxEdgeSq <= maxEdgeSqLimit) preserve bit-identical IEEE-754 keys (-score).
        double ComputePriority(double score, double maxEdgeSq)
        {
            if (maxEdgeLength is double req && maxEdgeSq > maxEdgeSqLimit)
            {
                double scaledEdgeScore = (Math.Sqrt(maxEdgeSq) / req) * vectorErrorTolerance;
                return -Math.Max(score, scaledEdgeScore);
            }

            return -score;
        }

        bool TryScoreClosedTriangle(int triIdx, out double meas, out double score, out double maxEdgeSq)
        {
            meas = 0.0;
            score = 0.0;
            maxEdgeSq = 0.0;
            CubeSphereFace face = triFaces[triIdx];
            (int a, int b, int c) = tris[triIdx];
            if (!bindings[a].TryGet(face, out (double Alpha, double Beta) pa) ||
                !bindings[b].TryGet(face, out (double Alpha, double Beta) pb) ||
                !bindings[c].TryGet(face, out (double Alpha, double Beta) pc))
            {
                return false;
            }

            maxEdgeSq = CubeSphereLeppKernel.MaxEdgeSq3D(a, b, c, posList);
            if (!double.IsFinite(maxEdgeSq))
            {
                return false;
            }

            return CubeSphereLeppKernel.TryEvaluateTriangleVectorError7(
                face, pa, pb, pc, posList[a], posList[b], posList[c],
                center, radius, fullSampleEvaluator, fastPositionNormalEvaluator,
                vectorErrorTolerance, demandEvaluator, out meas, out score);
        }

        bool TryRescoreAndEnqueue(int triIdx)
        {
            if (!TryScoreClosedTriangle(triIdx, out double meas, out double score, out double maxEdgeSq))
            {
                return false;
            }

            triMeasured[triIdx] = meas;
            triScore[triIdx] = score;
            triMaxEdgeSq[triIdx] = maxEdgeSq;
            if (NeedsRefine(score, maxEdgeSq))
            {
                heap.Enqueue(triIdx, ComputePriority(score, maxEdgeSq));
            }

            return true;
        }
    }
}
