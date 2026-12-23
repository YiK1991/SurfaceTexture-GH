using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Post-lift 3D overlong-edge subdivision for cylindrical demand meshes.</summary>
internal static class CylinderEdgeSubdivider3D
{
    internal static bool HasOverlongEdge3D(
        IReadOnlyList<CylinderDemandMesh.LiftedPoint> lifted,
        IReadOnlyList<(int A, int B, int C)> tris2D,
        double maxEdgeModelUnits)
    {
        double limitSq = maxEdgeModelUnits * maxEdgeModelUnits;
        for (int t = 0; t < tris2D.Count; t++)
        {
            (int a, int b, int c) = tris2D[t];
            if (EdgeLengthSq3D(lifted, a, b) > limitSq ||
                EdgeLengthSq3D(lifted, b, c) > limitSq ||
                EdgeLengthSq3D(lifted, c, a) > limitSq)
            {
                return true;
            }
        }

        return false;
    }

    private static double EdgeLengthSq3D(IReadOnlyList<CylinderDemandMesh.LiftedPoint> lifted, int a, int b)
    {
        CylinderDemandMesh.LiftedPoint pa = lifted[a];
        CylinderDemandMesh.LiftedPoint pb = lifted[b];
        double dx = pb.Px - pa.Px;
        double dy = pb.Py - pa.Py;
        double dz = pb.Pz - pa.Pz;
        return (dx * dx) + (dy * dy) + (dz * dz);
    }

    internal static void SubdivideOverlongEdges3D(
        CylinderMappingFrame frame,
        TextureField processedField,
        TextureNeutral neutral,
        double height,
        bool inwardNormal,
        double thetaStart,
        double thetaEnd,
        bool isFullClosed,
        double sMin,
        double sMax,
        double snapEpsS,
        double snapEpsZ,
        double maxEdgeModelUnits,
        int maxFinalTriangles,
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D,
        List<CylinderDemandMesh.LiftedPoint> liftedPoints,
        ref int manualSplitCount,
        out bool manualBudgetLimited)
    {
        manualBudgetLimited = false;
        if (tris2D.Count == 0 || !double.IsFinite(maxEdgeModelUnits) || !(maxEdgeModelUnits > 0.0) ||
            !HasOverlongEdge3D(liftedPoints, tris2D, maxEdgeModelUnits))
        {
            return;
        }

        double limitSq = maxEdgeModelUnits * maxEdgeModelUnits;
        double seamTolZ = Math.Max(snapEpsZ, 1e-9);
        var triAlive = new List<bool>(tris2D.Count);
        for (int i = 0; i < tris2D.Count; i++)
        {
            triAlive.Add(true);
        }

        int liveTriCount = tris2D.Count;
        var edgeTris = new Dictionary<(int Lo, int Hi), List<int>>(tris2D.Count * 2);
        var leftSeamEdges = isFullClosed ? new HashSet<(int Lo, int Hi)>() : null;
        var rightSeamEdges = isFullClosed ? new HashSet<(int Lo, int Hi)>() : null;
        var pq = new PriorityQueue<(int Lo, int Hi, double ExpectedLenSq), double>(tris2D.Count);

        static (int Lo, int Hi) EdgeKey(int a, int b) => a < b ? (a, b) : (b, a);

        bool IsLeftSeamEdge(int a, int b) =>
            isFullClosed &&
            Math.Abs(coords2D[a].S - sMin) <= snapEpsS &&
            Math.Abs(coords2D[b].S - sMin) <= snapEpsS;

        bool IsRightSeamEdge(int a, int b) =>
            isFullClosed &&
            Math.Abs(coords2D[a].S - sMax) <= snapEpsS &&
            Math.Abs(coords2D[b].S - sMax) <= snapEpsS;

        void RegisterEdge(int a, int b, int triIdx, bool enqueueOverlong)
        {
            var key = EdgeKey(a, b);
            if (!edgeTris.TryGetValue(key, out List<int>? list))
            {
                list = new List<int>(2);
                edgeTris.Add(key, list);
                if (IsLeftSeamEdge(key.Lo, key.Hi))
                {
                    leftSeamEdges!.Add(key);
                }
                else if (IsRightSeamEdge(key.Lo, key.Hi))
                {
                    rightSeamEdges!.Add(key);
                }
            }

            list.Add(triIdx);
            if (enqueueOverlong)
            {
                double lenSq = EdgeLengthSq3D(liftedPoints, key.Lo, key.Hi);
                if (double.IsFinite(lenSq) && lenSq > limitSq)
                {
                    pq.Enqueue((key.Lo, key.Hi, lenSq), -lenSq);
                }
            }
        }

        void UnregisterEdge(int a, int b, int triIdx)
        {
            var key = EdgeKey(a, b);
            if (!edgeTris.TryGetValue(key, out List<int>? list))
            {
                return;
            }

            list.Remove(triIdx);
            if (list.Count == 0)
            {
                edgeTris.Remove(key);
                leftSeamEdges?.Remove(key);
                rightSeamEdges?.Remove(key);
            }
        }

        for (int t = 0; t < tris2D.Count; t++)
        {
            (int a, int b, int c) = tris2D[t];
            RegisterEdge(a, b, t, enqueueOverlong: true);
            RegisterEdge(b, c, t, enqueueOverlong: true);
            RegisterEdge(c, a, t, enqueueOverlong: true);
        }

        bool TryFindSeamTwin((int Lo, int Hi) selfKey, bool selfOnLeft, out (int Lo, int Hi) twinKey)
        {
            twinKey = default;
            HashSet<(int Lo, int Hi)>? targetSet = selfOnLeft ? rightSeamEdges : leftSeamEdges;
            if (targetSet is null || targetSet.Count == 0)
            {
                return false;
            }

            double za = coords2D[selfKey.Lo].Z;
            double zb = coords2D[selfKey.Hi].Z;
            double sLo = Math.Min(za, zb);
            double sHi = Math.Max(za, zb);
            double bestErr = double.PositiveInfinity;
            bool found = false;

            foreach ((int Lo, int Hi) candidate in targetSet)
            {
                double tza = coords2D[candidate.Lo].Z;
                double tzb = coords2D[candidate.Hi].Z;
                double cLo = Math.Min(tza, tzb);
                double cHi = Math.Max(tza, tzb);
                double err = Math.Max(Math.Abs(cLo - sLo), Math.Abs(cHi - sHi));
                if (err <= seamTolZ && err < bestErr &&
                    edgeTris.TryGetValue(candidate, out List<int>? inc) && inc.Count > 0)
                {
                    bestErr = err;
                    twinKey = candidate;
                    found = true;
                }
            }

            return found;
        }

        bool CanSplitIncidentTriangles(
            IReadOnlyList<int> incident,
            int lo,
            int hi,
            (double S, double Z) midCoord)
        {
            for (int i = 0; i < incident.Count; i++)
            {
                int t = incident[i];
                if (!triAlive[t])
                {
                    continue;
                }

                (int ia, int ib, int ic) = tris2D[t];
                int opp;
                if ((ia == lo && ib == hi) || (ib == lo && ia == hi)) opp = ic;
                else if ((ib == lo && ic == hi) || (ic == lo && ib == hi)) opp = ia;
                else opp = ib;

                double baseCross = CylinderDemandMesh.Cross2D(coords2D[ia], coords2D[ib], coords2D[ic]);
                if (!double.IsFinite(baseCross) || baseCross == 0.0)
                {
                    return false;
                }

                bool abIsEdge = (ia == lo && ib == hi) || (ib == lo && ia == hi);
                bool bcIsEdge = (ib == lo && ic == hi) || (ic == lo && ib == hi);
                int e0 = abIsEdge ? ia : bcIsEdge ? ib : ic;
                int e1 = abIsEdge ? ib : bcIsEdge ? ic : ia;
                double c1 = CylinderDemandMesh.Cross2D(coords2D[e0], midCoord, coords2D[opp]);
                double c2 = CylinderDemandMesh.Cross2D(midCoord, coords2D[e1], coords2D[opp]);
                if (!double.IsFinite(c1) || !double.IsFinite(c2) ||
                    c1 * baseCross <= 0.0 || c2 * baseCross <= 0.0)
                {
                    return false;
                }
            }

            return true;
        }

        void SplitIncidentTriangles(int[] incidentSnapshot, int lo, int hi, int midIdx)
        {
            for (int i = 0; i < incidentSnapshot.Length; i++)
            {
                int t = incidentSnapshot[i];
                if (!triAlive[t])
                {
                    continue;
                }

                (int ia, int ib, int ic) = tris2D[t];
                int e0, e1, opp;
                if ((ia == lo && ib == hi) || (ib == lo && ia == hi))
                {
                    e0 = ia;
                    e1 = ib;
                    opp = ic;
                }
                else if ((ib == lo && ic == hi) || (ic == lo && ib == hi))
                {
                    e0 = ib;
                    e1 = ic;
                    opp = ia;
                }
                else
                {
                    e0 = ic;
                    e1 = ia;
                    opp = ib;
                }

                triAlive[t] = false;
                liveTriCount--;
                UnregisterEdge(ia, ib, t);
                UnregisterEdge(ib, ic, t);
                UnregisterEdge(ic, ia, t);

                int tNew1 = tris2D.Count;
                tris2D.Add((e0, midIdx, opp));
                triAlive.Add(true);
                liveTriCount++;
                RegisterEdge(e0, midIdx, tNew1, enqueueOverlong: true);
                RegisterEdge(midIdx, opp, tNew1, enqueueOverlong: true);
                RegisterEdge(opp, e0, tNew1, enqueueOverlong: false);

                int tNew2 = tris2D.Count;
                tris2D.Add((midIdx, e1, opp));
                triAlive.Add(true);
                liveTriCount++;
                RegisterEdge(midIdx, e1, tNew2, enqueueOverlong: true);
                RegisterEdge(e1, opp, tNew2, enqueueOverlong: false);
                RegisterEdge(opp, midIdx, tNew2, enqueueOverlong: false);
            }
        }

        int maxOps = Math.Max(1024, maxFinalTriangles * 2);
        while (pq.Count > 0 && manualSplitCount < maxOps)
        {
            (int lo, int hi, double expectedLenSq) = pq.Dequeue();
            var selfKey = EdgeKey(lo, hi);
            if (!edgeTris.TryGetValue(selfKey, out List<int>? selfInc) || selfInc.Count == 0)
            {
                continue;
            }

            double actualLenSq = EdgeLengthSq3D(liftedPoints, selfKey.Lo, selfKey.Hi);
            if (!double.IsFinite(actualLenSq) || actualLenSq <= limitSq ||
                Math.Abs(actualLenSq - expectedLenSq) > 1e-12 * Math.Max(1.0, actualLenSq))
            {
                if (double.IsFinite(actualLenSq) && actualLenSq > limitSq)
                {
                    pq.Enqueue((selfKey.Lo, selfKey.Hi, actualLenSq), -actualLenSq);
                }

                continue;
            }

            bool onLeftSeam = IsLeftSeamEdge(selfKey.Lo, selfKey.Hi);
            bool onRightSeam = !onLeftSeam && IsRightSeamEdge(selfKey.Lo, selfKey.Hi);
            bool isSeam = onLeftSeam || onRightSeam;

            (int Lo, int Hi) twinKey = default;
            List<int>? twinInc = null;
            if (isSeam)
            {
                if (!TryFindSeamTwin(selfKey, onLeftSeam, out twinKey) ||
                    !edgeTris.TryGetValue(twinKey, out twinInc) ||
                    twinInc.Count == 0)
                {
                    continue;
                }
            }

            int addedTriangles = isSeam ? (selfInc.Count + twinInc!.Count) : selfInc.Count;
            if (liveTriCount + addedTriangles > maxFinalTriangles)
            {
                manualBudgetLimited = true;
                break;
            }

            (double sA, double zA) = coords2D[selfKey.Lo];
            (double sB, double zB) = coords2D[selfKey.Hi];
            double sMid = isSeam ? (onLeftSeam ? sMin : sMax) : 0.5 * (sA + sB);
            double zMid = 0.5 * (zA + zB);
            if ((sMid == sA && zMid == zA) || (sMid == sB && zMid == zB))
            {
                continue;
            }

            double ds2D = sB - sA;
            double dz2D = zB - zA;
            if (!((ds2D * ds2D) + (dz2D * dz2D) > 0.0))
            {
                continue;
            }

            if (!CanSplitIncidentTriangles(selfInc, selfKey.Lo, selfKey.Hi, (sMid, zMid)))
            {
                continue;
            }

            double sTwin = onLeftSeam ? sMax : sMin;
            if (isSeam && !CanSplitIncidentTriangles(twinInc!, twinKey.Lo, twinKey.Hi, (sTwin, zMid)))
            {
                continue;
            }

            CylinderDemandMesh.LiftedPoint midLifted = CylinderSurfaceLifter.LiftVertex2D(
                frame, processedField, neutral, height, inwardNormal,
                thetaStart, thetaEnd, isFullClosed, sMin, sMax, sMid, zMid);

            CylinderDemandMesh.LiftedPoint aLifted = liftedPoints[selfKey.Lo];
            CylinderDemandMesh.LiftedPoint bLifted = liftedPoints[selfKey.Hi];
            bool tiny2DSpan = (ds2D * ds2D) + (dz2D * dz2D) <= 1e-12;
            if (tiny2DSpan &&
                (((float)midLifted.Px == (float)aLifted.Px && (float)midLifted.Py == (float)aLifted.Py && (float)midLifted.Pz == (float)aLifted.Pz) ||
                 ((float)midLifted.Px == (float)bLifted.Px && (float)midLifted.Py == (float)bLifted.Py && (float)midLifted.Pz == (float)bLifted.Pz)))
            {
                continue;
            }

            int[] selfSnapshot = selfInc.ToArray();
            int midIdx = coords2D.Count;
            coords2D.Add((sMid, zMid));
            liftedPoints.Add(midLifted);

            if (isSeam)
            {
                int[] twinSnapshot = twinInc!.ToArray();
                CylinderDemandMesh.LiftedPoint twinMidLifted = CylinderSurfaceLifter.LiftVertex2D(
                    frame, processedField, neutral, height, inwardNormal,
                    thetaStart, thetaEnd, isFullClosed, sMin, sMax, sTwin, zMid);
                int twinMidIdx = coords2D.Count;
                coords2D.Add((sTwin, zMid));
                liftedPoints.Add(twinMidLifted);

                SplitIncidentTriangles(selfSnapshot, selfKey.Lo, selfKey.Hi, midIdx);
                SplitIncidentTriangles(twinSnapshot, twinKey.Lo, twinKey.Hi, twinMidIdx);
                manualSplitCount += 2;
            }
            else
            {
                SplitIncidentTriangles(selfSnapshot, selfKey.Lo, selfKey.Hi, midIdx);
                manualSplitCount++;
            }
        }

        int writeIdx = 0;
        for (int t = 0; t < tris2D.Count; t++)
        {
            if (triAlive[t])
            {
                tris2D[writeIdx++] = tris2D[t];
            }
        }

        if (writeIdx < tris2D.Count)
        {
            tris2D.RemoveRange(writeIdx, tris2D.Count - writeIdx);
        }
    }
}
