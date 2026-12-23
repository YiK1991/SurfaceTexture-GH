using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Single-chart and conforming two-chart adaptive cube-sphere builders.</summary>
internal static class CubeSphereOpenChartBuilders
{
    /// <summary>
    /// Builds a conforming single-chart adaptive triangulation on <paramref name="face"/> driven jointly
    /// by spherical curvature and <paramref name="displacementEvaluator"/> via Rivara LEPP terminal-edge
    /// bisection until all triangles satisfy <paramref name="vectorErrorTolerance"/> or reach
    /// <paramref name="maxTriangles"/>.
    /// </summary>
    internal static bool TryBuildAdaptiveSingleChart(
        CubeSphereFace face,
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSphereSample, double> displacementEvaluator,
        double vectorErrorTolerance,
        int maxTriangles,
        out CubeSphereChartMesh? result,
        CubeSphereTriangleDemandEvaluator? demandEvaluator = null)
    {
        result = null;
        if (!center.IsFinite || !double.IsFinite(radius) || !(radius > 0.0) ||
            displacementEvaluator is null ||
            !double.IsFinite(vectorErrorTolerance) || !(vectorErrorTolerance > 0.0) ||
            maxTriangles < 2)
        {
            return false;
        }

        const double lim = CubeSphereChart.MaxAbsAngle;
        var paramList = new List<(double Alpha, double Beta)>(64)
        {
            (-lim, -lim),
            ( lim, -lim),
            ( lim,  lim),
            (-lim,  lim),
        };
        var posList = new List<CubeSpherePoint3>(64);
        for (int i = 0; i < 4; i++)
        {
            if (!CubeSphereLeppKernel.TryEvalDisplaced(face, paramList[i].Alpha, paramList[i].Beta, center, radius, displacementEvaluator, null, out CubeSpherePoint3 p))
            {
                return false;
            }

            posList.Add(p);
        }

        var tris = new List<(int A, int B, int C)>(128)
        {
            (0, 1, 2),
            (0, 2, 3),
        };

        var edgeToTris = new Dictionary<(int Lo, int Hi), (int T0, int T1)>(256);
        CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, 0, 1, 0);
        CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, 1, 2, 0);
        CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, 2, 0, 0);
        CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, 0, 2, 1);
        CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, 2, 3, 1);
        CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, 3, 0, 1);

        var heap = new PriorityQueue<int, double>();
        var triMeasured = new List<double>(128);
        var triScore = new List<double>(128);
        for (int ti = 0; ti < tris.Count; ti++)
        {
            if (!CubeSphereLeppKernel.TryScoreTriangle(face, tris[ti], paramList, posList, center, radius, displacementEvaluator, vectorErrorTolerance, demandEvaluator, out double meas, out double score))
            {
                return false;
            }

            triMeasured.Add(meas);
            triScore.Add(score);
            if (score > vectorErrorTolerance)
            {
                heap.Enqueue(ti, -score);
            }
        }

        var leppVisited = new HashSet<int>();
        bool budgetLimited = false;
        while (heap.Count > 0)
        {
            int ti = heap.Dequeue();
            if (triScore[ti] <= vectorErrorTolerance)
            {
                continue;
            }

            if (!CubeSphereLeppKernel.TryTraceTerminalEdge(ti, tris, posList, edgeToTris, leppVisited, out int gLo, out int gHi, out (int T0, int T1) inc))
            {
                return false;
            }

            int added = inc.T1 >= 0 ? 2 : 1;
            if (tris.Count + added > maxTriangles)
            {
                budgetLimited = true;
                break;
            }

            if (!CubeSphereLeppKernel.TryComputeChartEdgeMidpoint(face, paramList[gLo], paramList[gHi], out double midA, out double midB) ||
                !CubeSphereLeppKernel.TryEvalDisplaced(face, midA, midB, center, radius, displacementEvaluator, null, out CubeSpherePoint3 midPos))
            {
                return false;
            }

            int gMid = paramList.Count;
            paramList.Add((midA, midB));
            posList.Add(midPos);
            edgeToTris.Remove((gLo, gHi));

            if (!CubeSphereLeppKernel.SplitTriangleAlongEdge(inc.T0, gLo, gHi, gMid, tris, edgeToTris, out int t0New))
            {
                return false;
            }

            triMeasured.Add(0.0);
            triScore.Add(0.0);
            if (!TryRescoreAndEnqueue(inc.T0) || !TryRescoreAndEnqueue(t0New))
            {
                return false;
            }

            if (inc.T1 >= 0)
            {
                if (!CubeSphereLeppKernel.SplitTriangleAlongEdge(inc.T1, gLo, gHi, gMid, tris, edgeToTris, out int t1New))
                {
                    return false;
                }

                triMeasured.Add(0.0);
                triScore.Add(0.0);
                if (!TryRescoreAndEnqueue(inc.T1) || !TryRescoreAndEnqueue(t1New))
                {
                    return false;
                }
            }

            if (ti != inc.T0 && ti != inc.T1 && triScore[ti] > vectorErrorTolerance)
            {
                heap.Enqueue(ti, -triScore[ti]);
            }
        }

        double maxMeasured = 0.0;
        bool unresolvedHint = false;
        for (int ti = 0; ti < triMeasured.Count; ti++)
        {
            if (triMeasured[ti] > maxMeasured) maxMeasured = triMeasured[ti];
            if (triScore[ti] > vectorErrorTolerance && triMeasured[ti] <= vectorErrorTolerance)
            {
                unresolvedHint = true;
            }
        }

        result = new CubeSphereChartMesh(
            face,
            paramList.ToArray(),
            posList.ToArray(),
            tris.ToArray(),
            maxMeasured,
            budgetLimited,
            unresolvedHint);
        return true;

        bool TryRescoreAndEnqueue(int triIdx)
        {
            if (!CubeSphereLeppKernel.TryScoreTriangle(face, tris[triIdx], paramList, posList, center, radius, displacementEvaluator, vectorErrorTolerance, demandEvaluator, out double meas, out double score))
            {
                return false;
            }

            triMeasured[triIdx] = meas;
            triScore[triIdx] = score;
            if (score > vectorErrorTolerance)
            {
                heap.Enqueue(triIdx, -score);
            }

            return true;
        }
    }

    /// <summary>
    /// Builds two adjacent CubeSphere charts sharing <paramref name="sharedEdgeId"/> into a single
    /// conforming vertex-welded mesh via Rivara LEPP terminal-edge bisection. Smooth chart seams share
    /// identical canonical great-circle stations projected into each chart via
    /// <see cref="CubeSphereChart.TryProjectOntoFace"/> without Miter.
    /// </summary>
    internal static bool TryBuildConformingTwoChartPair(
        int sharedEdgeId,
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSphereSample, double> displacementEvaluator,
        double vectorErrorTolerance,
        int maxTriangles,
        out CubeSphereTwoChartMesh? result,
        CubeSphereTriangleDemandEvaluator? demandEvaluator = null)
    {
        result = null;
        if ((uint)sharedEdgeId >= (uint)CubeSphereChart.SharedEdges.Length ||
            !center.IsFinite || !double.IsFinite(radius) || !(radius > 0.0) ||
            displacementEvaluator is null ||
            !double.IsFinite(vectorErrorTolerance) || !(vectorErrorTolerance > 0.0) ||
            maxTriangles < 4)
        {
            return false;
        }

        CubeSphereEdgeTopology edge = CubeSphereChart.SharedEdges[sharedEdgeId];
        CubeSphereFace faceA = edge.FaceA;
        CubeSphereFace faceB = edge.FaceB;
        const double lim = CubeSphereChart.MaxAbsAngle;

        var posList = new List<CubeSpherePoint3>(128);
        var paramA = new List<(double Alpha, double Beta)?>(128);
        var paramB = new List<(double Alpha, double Beta)?>(128);
        var isSharedSeamVert = new List<bool>(128);

        int AddChartOnlyVertex(CubeSphereFace face, double alpha, double beta, out bool ok)
        {
            ok = CubeSphereLeppKernel.TryEvalDisplaced(face, alpha, beta, center, radius, displacementEvaluator, null, out CubeSpherePoint3 p);
            if (!ok) return -1;
            int idx = posList.Count;
            posList.Add(p);
            paramA.Add(face == faceA ? (alpha, beta) : null);
            paramB.Add(face == faceB ? (alpha, beta) : null);
            isSharedSeamVert.Add(false);
            return idx;
        }

        int AddSharedSeamVertex(CubeSpherePoint3 unitNormal, out bool ok)
        {
            ok = false;
            if (!CubeSphereChart.TryProjectOntoFace(faceA, unitNormal, out double aA, out double bA) ||
                !CubeSphereChart.TryProjectOntoFace(faceB, unitNormal, out double aB, out double bB) ||
                !CubeSphereLeppKernel.TryEvalDisplaced(faceA, aA, bA, center, radius, displacementEvaluator, null, out CubeSpherePoint3 p))
            {
                return -1;
            }

            int idx = posList.Count;
            posList.Add(p);
            paramA.Add((aA, bA));
            paramB.Add((aB, bB));
            isSharedSeamVert.Add(true);
            ok = true;
            return idx;
        }

        CubeSpherePoint3 nStart = CubeSphereChart.SharedCornerUnitDirections[edge.StartCornerId];
        CubeSpherePoint3 nEnd = CubeSphereChart.SharedCornerUnitDirections[edge.EndCornerId];
        int vStart = AddSharedSeamVertex(nStart, out bool ok0);
        int vEnd = AddSharedSeamVertex(nEnd, out bool ok1);
        if (!ok0 || !ok1)
        {
            return false;
        }

        int[] cornersA = BuildFaceCorners(faceA, vStart, vEnd, paramA, out bool okA);
        int[] cornersB = BuildFaceCorners(faceB, vStart, vEnd, paramB, out bool okB);
        if (!okA || !okB)
        {
            return false;
        }

        var tris = new List<(int A, int B, int C)>(256)
        {
            (cornersA[0], cornersA[1], cornersA[2]),
            (cornersA[0], cornersA[2], cornersA[3]),
            (cornersB[0], cornersB[1], cornersB[2]),
            (cornersB[0], cornersB[2], cornersB[3]),
        };
        var triFace = new List<int>(256) { 0, 0, 1, 1 };

        var edgeToTris = new Dictionary<(int Lo, int Hi), (int T0, int T1)>(512);
        for (int ti = 0; ti < tris.Count; ti++)
        {
            (int a, int b, int c) = tris[ti];
            CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, a, b, ti);
            CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, b, c, ti);
            CubeSphereLeppKernel.RegisterEdgeTri(edgeToTris, c, a, ti);
        }

        var heap = new PriorityQueue<int, double>();
        var triMeasured = new List<double>(256);
        var triScore = new List<double>(256);
        for (int ti = 0; ti < tris.Count; ti++)
        {
            if (!TryScoreTwoChartTriangle(ti, out double meas, out double score))
            {
                return false;
            }

            triMeasured.Add(meas);
            triScore.Add(score);
            if (score > vectorErrorTolerance)
            {
                heap.Enqueue(ti, -score);
            }
        }

        var leppVisited = new HashSet<int>();
        bool budgetLimited = false;
        while (heap.Count > 0)
        {
            int ti = heap.Dequeue();
            if (triScore[ti] <= vectorErrorTolerance)
            {
                continue;
            }

            if (!CubeSphereLeppKernel.TryTraceTerminalEdge(ti, tris, posList, edgeToTris, leppVisited, out int gLo, out int gHi, out (int T0, int T1) inc))
            {
                return false;
            }

            int added = inc.T1 >= 0 ? 2 : 1;
            if (tris.Count + added > maxTriangles)
            {
                budgetLimited = true;
                break;
            }

            bool isSharedSeamEdge = inc.T1 >= 0 && triFace[inc.T0] != triFace[inc.T1];
            int gMid;
            if (isSharedSeamEdge)
            {
                if (paramA[gLo] is not { } pLoA || paramA[gHi] is not { } pHiA ||
                    !CubeSphereLeppKernel.TryComputeUnitNormalMidpoint(faceA, pLoA, pHiA, out CubeSpherePoint3 midUnitN))
                {
                    return false;
                }

                gMid = AddSharedSeamVertex(midUnitN, out bool okMid);
                if (!okMid)
                {
                    return false;
                }
            }
            else
            {
                int ownerIdx = triFace[inc.T0];
                CubeSphereFace ownerFace = ownerIdx == 0 ? faceA : faceB;
                List<(double Alpha, double Beta)?> ownerParams = ownerIdx == 0 ? paramA : paramB;
                if (ownerParams[gLo] is not { } pLo || ownerParams[gHi] is not { } pHi ||
                    !CubeSphereLeppKernel.TryComputeChartEdgeMidpoint(ownerFace, pLo, pHi, out double midA, out double midB))
                {
                    return false;
                }

                gMid = AddChartOnlyVertex(ownerFace, midA, midB, out bool okMid);
                if (!okMid)
                {
                    return false;
                }
            }

            edgeToTris.Remove((gLo, gHi));

            if (!CubeSphereLeppKernel.SplitTriangleAlongEdge(inc.T0, gLo, gHi, gMid, tris, edgeToTris, out int t0New))
            {
                return false;
            }

            triFace.Add(triFace[inc.T0]);
            triMeasured.Add(0.0);
            triScore.Add(0.0);
            if (!TryRescoreAndEnqueue(inc.T0) || !TryRescoreAndEnqueue(t0New))
            {
                return false;
            }

            if (inc.T1 >= 0)
            {
                if (!CubeSphereLeppKernel.SplitTriangleAlongEdge(inc.T1, gLo, gHi, gMid, tris, edgeToTris, out int t1New))
                {
                    return false;
                }

                triFace.Add(triFace[inc.T1]);
                triMeasured.Add(0.0);
                triScore.Add(0.0);
                if (!TryRescoreAndEnqueue(inc.T1) || !TryRescoreAndEnqueue(t1New))
                {
                    return false;
                }
            }

            if (ti != inc.T0 && ti != inc.T1 && triScore[ti] > vectorErrorTolerance)
            {
                heap.Enqueue(ti, -triScore[ti]);
            }
        }

        double maxMeasured = 0.0;
        bool unresolvedHint = false;
        for (int ti = 0; ti < triMeasured.Count; ti++)
        {
            if (triMeasured[ti] > maxMeasured) maxMeasured = triMeasured[ti];
            if (triScore[ti] > vectorErrorTolerance && triMeasured[ti] <= vectorErrorTolerance)
            {
                unresolvedHint = true;
            }
        }

        int sharedVertCount = 0;
        for (int vi = 0; vi < isSharedSeamVert.Count; vi++)
        {
            if (isSharedSeamVert[vi]) sharedVertCount++;
        }

        result = new CubeSphereTwoChartMesh(
            sharedEdgeId,
            faceA,
            faceB,
            posList.ToArray(),
            tris.ToArray(),
            triFace.ToArray(),
            sharedVertCount,
            maxMeasured,
            budgetLimited,
            unresolvedHint);
        return true;

        int[] BuildFaceCorners(
            CubeSphereFace face,
            int sharedStart,
            int sharedEnd,
            List<(double Alpha, double Beta)?> faceParams,
            out bool ok)
        {
            ok = true;
            var targets = new (double Alpha, double Beta)[]
            {
                (-lim, -lim),
                ( lim, -lim),
                ( lim,  lim),
                (-lim,  lim),
            };
            var ids = new int[4];
            for (int i = 0; i < 4; i++)
            {
                if (faceParams[sharedStart] is { } ps &&
                    Math.Abs(ps.Alpha - targets[i].Alpha) <= CubeSphereLeppKernel.BoundaryAngleTol &&
                    Math.Abs(ps.Beta - targets[i].Beta) <= CubeSphereLeppKernel.BoundaryAngleTol)
                {
                    ids[i] = sharedStart;
                }
                else if (faceParams[sharedEnd] is { } pe &&
                         Math.Abs(pe.Alpha - targets[i].Alpha) <= CubeSphereLeppKernel.BoundaryAngleTol &&
                         Math.Abs(pe.Beta - targets[i].Beta) <= CubeSphereLeppKernel.BoundaryAngleTol)
                {
                    ids[i] = sharedEnd;
                }
                else
                {
                    ids[i] = AddChartOnlyVertex(face, targets[i].Alpha, targets[i].Beta, out bool addedOk);
                    if (!addedOk)
                    {
                        ok = false;
                        return Array.Empty<int>();
                    }
                }
            }

            return ids;
        }

        bool TryScoreTwoChartTriangle(int triIdx, out double meas, out double score)
        {
            meas = 0.0;
            score = 0.0;
            int fIdx = triFace[triIdx];
            CubeSphereFace face = fIdx == 0 ? faceA : faceB;
            List<(double Alpha, double Beta)?> fParams = fIdx == 0 ? paramA : paramB;
            (int a, int b, int c) = tris[triIdx];
            if (fParams[a] is not { } pa || fParams[b] is not { } pb || fParams[c] is not { } pc)
            {
                return false;
            }

            return CubeSphereLeppKernel.TryEvaluateTriangleVectorError7(
                face, pa, pb, pc, posList[a], posList[b], posList[c],
                center, radius, displacementEvaluator, null, vectorErrorTolerance, demandEvaluator, out meas, out score);
        }

        bool TryRescoreAndEnqueue(int triIdx)
        {
            if (!TryScoreTwoChartTriangle(triIdx, out double meas, out double score))
            {
                return false;
            }

            triMeasured[triIdx] = meas;
            triScore[triIdx] = score;
            if (score > vectorErrorTolerance)
            {
                heap.Enqueue(triIdx, -score);
            }

            return true;
        }
    }
}
