using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Canonical closed-circumference seam topology for cylindrical displacement meshes.
/// Commensurate seams weld every matched axial station 1:1; non-commensurate seams weld stations whose
/// lifted 3D positions coincide (including Float32 identity) and stitch genuine radial displacement jumps
/// with an explicit watertight, consistently oriented radial step wall without silently rescaling periods.
/// </summary>
internal static class CylinderSeamClosure
{
    internal static int AppendClosedCircumferenceMesh(
        IReadOnlyList<(double S, double Z)> coords2D,
        IReadOnlyList<(int A, int B, int C)> tris2D,
        CylinderDemandMesh.LiftedPoint[] liftedPoints,
        IReadOnlyList<(double Z, int Idx)> leftSeamVerts,
        IReadOnlyList<(double Z, int Idx)> rightSeamVerts,
        double sMin,
        double sMax,
        bool forceWeldAll,
        double seamZMatchTol,
        double seamWeldEps,
        bool inwardNormal,
        List<CylinderDemandVertex> finalVertices,
        List<CylinderDemandTriangle> finalTriangles)
    {
        if (leftSeamVerts.Count != rightSeamVerts.Count || leftSeamVerts.Count < 2)
        {
            throw new InvalidOperationException(
                $"Closed seam stations failed 1:1 count parity (left={leftSeamVerts.Count}, right={rightSeamVerts.Count}).");
        }

        int stationCount = leftSeamVerts.Count;
        var weldToLeft = new int[coords2D.Count];
        Array.Fill(weldToLeft, -1);

        for (int i = 0; i < stationCount; i++)
        {
            double lZ = leftSeamVerts[i].Z;
            double rZ = rightSeamVerts[i].Z;
            double zDiff = Math.Abs(lZ - rZ);
            if (!double.IsFinite(zDiff) || zDiff > seamZMatchTol)
            {
                throw new InvalidOperationException(
                    $"Closed seam station {i} failed 1:1 Z match (leftZ={lZ:R}, rightZ={rZ:R}, diff={zDiff:E3}, tol={seamZMatchTol:E3}).");
            }

            int lIdx = leftSeamVerts[i].Idx;
            int rIdx = rightSeamVerts[i].Idx;
            CylinderDemandMesh.LiftedPoint lp = liftedPoints[lIdx];
            CylinderDemandMesh.LiftedPoint rp = liftedPoints[rIdx];
            bool coincidesFloat32 =
                (float)lp.Px == (float)rp.Px &&
                (float)lp.Py == (float)rp.Py &&
                (float)lp.Pz == (float)rp.Pz;
            if (forceWeldAll || coincidesFloat32 || Distance3D(in lp, in rp) <= seamWeldEps)
            {
                weldToLeft[rIdx] = lIdx;
            }
        }

        var compactMap = new int[coords2D.Count];
        Array.Fill(compactMap, -1);
        for (int i = 0; i < coords2D.Count; i++)
        {
            if (weldToLeft[i] >= 0)
            {
                continue;
            }

            bool onSeam = coords2D[i].S == sMin || coords2D[i].S == sMax;
            compactMap[i] = finalVertices.Count;
            finalVertices.Add(CylinderDemandMesh.ToDemandVertex(in liftedPoints[i], onSeam));
        }

        for (int t = 0; t < tris2D.Count; t++)
        {
            (int ia, int ib, int ic) = tris2D[t];
            int ra = compactMap[weldToLeft[ia] >= 0 ? weldToLeft[ia] : ia];
            int rb = compactMap[weldToLeft[ib] >= 0 ? weldToLeft[ib] : ib];
            int rc = compactMap[weldToLeft[ic] >= 0 ? weldToLeft[ic] : ic];
            if (ra == rb || rb == rc || ra == rc)
            {
                throw new InvalidOperationException(
                    $"Closed seam closure produced degenerate lateral triangle at index {t} ({ra}, {rb}, {rc}).");
            }

            finalTriangles.Add(inwardNormal
                ? new CylinderDemandTriangle(ra, rc, rb)
                : new CylinderDemandTriangle(ra, rb, rc));
        }

        int stepWallTriangleCount = 0;
        var stationLeft = new int[stationCount];
        var stationRight = new int[stationCount];
        var stationSplit = new bool[stationCount];
        for (int k = 0; k < stationCount; k++)
        {
            int rIdx = rightSeamVerts[k].Idx;
            stationLeft[k] = compactMap[leftSeamVerts[k].Idx];
            stationRight[k] = compactMap[weldToLeft[rIdx] >= 0 ? weldToLeft[rIdx] : rIdx];
            stationSplit[k] = stationLeft[k] != stationRight[k];
        }

        // One shared authority: the same four-case emitter the patch-side caller uses.
        var stepWall = new List<(int A, int B, int C)>();
        stepWallTriangleCount = AppendStepWallTriangles(
            stationLeft, stationRight, stationSplit, inwardNormal, stepWall);
        foreach ((int A, int B, int C) triangle in stepWall)
        {
            finalTriangles.Add(new CylinderDemandTriangle(triangle.A, triangle.B, triangle.C));
        }

        return stepWallTriangleCount;
    }

    /// <summary>
    /// Appends the single thetaStart ear triangle on the cap ring's own directed boundary half-edge
    /// <c>a -> b</c> that spans <paramref name="v0"/> and <paramref name="partner"/>. The ear triangle is emitted
    /// as <c>(b, a, earVertex)</c> so it counter-rotates against the main ring and inherits the cap's own normal.
    /// </summary>
    internal static bool TryAppendCapEar(
        IReadOnlyList<(int A, int B, int C)> triangles,
        int v0,
        int partner,
        int earVertex,
        out List<(int A, int B, int C)> grown)
    {
        grown = new List<(int A, int B, int C)>(triangles.Count + 1);
        for (int ti = 0; ti < triangles.Count; ti++)
        {
            grown.Add(triangles[ti]);
        }

        if (v0 < 0 || partner < 0 || v0 == partner)
        {
            return false;
        }

        for (int ti = 0; ti < triangles.Count; ti++)
        {
            (int ta, int tb, int tc) = triangles[ti];
            // The shared edge can sit on any of the three slots, so every edge is inspected.
            if (MatchesEdge(ta, tb, v0, partner))
            {
                grown.Add((tb, ta, earVertex));
                return true;
            }

            if (MatchesEdge(tb, tc, v0, partner))
            {
                grown.Add((tc, tb, earVertex));
                return true;
            }

            if (MatchesEdge(tc, ta, v0, partner))
            {
                grown.Add((ta, tc, earVertex));
                return true;
            }
        }

        return false;
    }

    private static bool MatchesEdge(int a, int b, int v0, int partner) =>
        (a == v0 && b == partner) || (a == partner && b == v0);

    /// <summary>
    /// Appends the four-case radial step wall shared by every closed-seam consumer. Station k joins station
    /// k+1; a station is split when its left and right identities did not weld.
    /// </summary>
    internal static int AppendStepWallTriangles(
        IReadOnlyList<int> leftIndex,
        IReadOnlyList<int> rightIndex,
        IReadOnlyList<bool> isSplit,
        bool inwardNormal,
        List<(int A, int B, int C)> target)
    {
        int added = 0;
        for (int k = 0; k + 1 < isSplit.Count; k++)
        {
            int lk = leftIndex[k];
            int rk = rightIndex[k];
            int lk1 = leftIndex[k + 1];
            int rk1 = rightIndex[k + 1];
            if (lk < 0 || rk < 0 || lk1 < 0 || rk1 < 0)
            {
                throw new InvalidOperationException($"Seam station {k} is missing a left or right vertex.");
            }

            bool kSplit = isSplit[k];
            bool k1Split = isSplit[k + 1];
            if (!kSplit && !k1Split)
            {
                continue;
            }

            void Add(int a, int b, int c)
            {
                if (a == b || b == c || a == c)
                {
                    throw new InvalidOperationException($"Seam step wall produced degenerate triangle at station {k}.");
                }

                target.Add(inwardNormal ? (a, c, b) : (a, b, c));
                added++;
            }

            if (!kSplit && k1Split)
            {
                Add(lk, lk1, rk1);
            }
            else if (kSplit && !k1Split)
            {
                Add(lk, lk1, rk);
            }
            else
            {
                Add(lk, lk1, rk1);
                Add(lk, rk1, rk);
            }
        }

        return added;
    }

    private static double Distance3D(in CylinderDemandMesh.LiftedPoint a, in CylinderDemandMesh.LiftedPoint b)
    {
        double dx = b.Px - a.Px;
        double dy = b.Py - a.Py;
        double dz = b.Pz - a.Pz;
        return Math.Sqrt((dx * dx) + (dy * dy) + (dz * dz));
    }
}
