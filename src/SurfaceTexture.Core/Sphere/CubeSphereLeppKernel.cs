using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>
/// Optional local texture-demand evaluator invoked only when the 7-point gnomonic vector-error
/// stencil passes (<c>sampledVectorError &lt;= vectorErrorTolerance</c>), cleanly separating
/// <paramref name="measuredWitnessError"/> (actual evaluated 3D vector residuals at real sphere
/// points) from <paramref name="refinementHintError"/> (unmeasured range-based scheduling hints)
/// per Doc 54 §7.1 C.
/// </summary>
internal delegate bool CubeSphereTriangleDemandEvaluator(
    CubeSphereFace face,
    (double U, double V) g0,
    (double U, double V) g1,
    (double U, double V) g2,
    CubeSpherePoint3 v0,
    CubeSpherePoint3 v1,
    CubeSpherePoint3 v2,
    double observedMinD,
    double observedMaxD,
    double sampledVectorError,
    out double measuredWitnessError,
    out double refinementHintError);

/// <summary>
/// Result of pure Core 3D vector-error-driven adaptive construction on a single CubeSphere chart (S1a).
/// </summary>
internal sealed record CubeSphereChartMesh(
    CubeSphereFace Face,
    (double Alpha, double Beta)[] ChartParams,
    CubeSpherePoint3[] DisplacedPositions,
    (int A, int B, int C)[] Triangles,
    double MaxMeasuredVectorError,
    bool BudgetLimited,
    bool HasUnresolvedDemandHint = false);

/// <summary>
/// Result of pure Core conforming two-chart CubeSphere construction across a smooth shared great-circle
/// edge without artificial miter offsets (S1b).
/// </summary>
internal sealed record CubeSphereTwoChartMesh(
    int SharedEdgeId,
    CubeSphereFace FaceA,
    CubeSphereFace FaceB,
    CubeSpherePoint3[] DisplacedPositions,
    (int A, int B, int C)[] Triangles,
    int[] TriangleFaceIndices,
    int SharedBoundaryVertexCount,
    double MaxMeasuredVectorError,
    bool BudgetLimited,
    bool HasUnresolvedDemandHint = false);

/// <summary>
/// Result of pure Core conforming six-chart closed watertight CubeSphere construction driven by
/// real 3D vector error <c>e(q) = ||Phi(q) - sum_i w_i X_i||</c> and optional post-displacement
/// 3D maximum edge control (S1c / S-01 / S-03).
/// <see cref="MaxMeasuredVectorError"/> strictly records actual evaluated 3D vector residuals and
/// is never polluted by unmeasured range hints; <see cref="FinalMaxEdgeLength"/> records the actual
/// post-displacement 3D maximum triangle edge length; <see cref="HasUnresolvedDemandHint"/> reports
/// whether any triangle still carried an unresolved hint above tolerance on exit.
/// </summary>
internal sealed record CubeSphereClosedMesh(
    CubeSpherePoint3[] DisplacedPositions,
    (int A, int B, int C)[] Triangles,
    CubeSphereFace[] TriangleFaces,
    ((double Alpha, double Beta) A, (double Alpha, double Beta) B, (double Alpha, double Beta) C)[] TriangleChartParams,
    int SharedSeamVertexCount,
    double MaxMeasuredVectorError,
    double FinalMaxEdgeLength,
    bool BudgetLimited,
    bool HasUnresolvedDemandHint = false);

/// <summary>Shared LEPP longest-edge bisection, edge-map bookkeeping and 7-point triangle scoring kernel for cube-sphere meshes.</summary>
internal static class CubeSphereLeppKernel
{
    internal const double BoundaryAngleTol = 1e-11;

    /// <summary>
    /// 7-point deterministic barycentric stencil: the 4 interior FinalMeshErrorReport weights plus
    /// the 3 edge midpoints so ordinary curvature and displacement errors align directly with
    /// bisection candidates; compact sub-triangle features are caught via the optional local
    /// <see cref="CubeSphereTriangleDemandEvaluator"/> hook rather than fixed sample inflation.
    /// </summary>
    private static readonly (double A, double B, double C)[] TriangleErrorSampleWeights7 =
    {
        (1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0),
        (2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0),
        (1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0),
        (1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0),
        (0.5, 0.5, 0.0),
        (0.0, 0.5, 0.5),
        (0.5, 0.0, 0.5),
    };

    internal static double MaxEdgeSq3D(int a, int b, int c, List<CubeSpherePoint3> posList)
    {
        double dab = (posList[a] - posList[b]).LengthSquared;
        double dbc = (posList[b] - posList[c]).LengthSquared;
        double dca = (posList[c] - posList[a]).LengthSquared;
        return Math.Max(dab, Math.Max(dbc, dca));
    }

    internal static bool TryTraceTerminalEdge(
        int startTri,
        List<(int A, int B, int C)> tris,
        List<CubeSpherePoint3> posList,
        Dictionary<(int Lo, int Hi), (int T0, int T1)> edgeToTris,
        HashSet<int> visited,
        out int gLo,
        out int gHi,
        out (int T0, int T1) incident)
    {
        visited.Clear();
        int curr = startTri;
        while (true)
        {
            (int a, int b, int c) = tris[curr];
            (int u, int v) = SelectLongestEdge3D(a, b, c, posList);
            (gLo, gHi) = EdgeKey(u, v);
            if (!edgeToTris.TryGetValue((gLo, gHi), out incident) || incident.T0 < 0)
            {
                return false;
            }

            if (incident.T1 < 0)
            {
                return true;
            }

            int other = incident.T0 == curr ? incident.T1 : incident.T0;
            (int oa, int ob, int oc) = tris[other];
            (int ou, int ov) = SelectLongestEdge3D(oa, ob, oc, posList);
            (int oLo, int oHi) = EdgeKey(ou, ov);
            if ((oLo == gLo && oHi == gHi) || !visited.Add(curr))
            {
                return true;
            }

            curr = other;
        }
    }

    internal static bool TryEvalDisplaced(
        CubeSphereFace face,
        double alpha,
        double beta,
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSphereSample, double>? fullSampleEvaluator,
        Func<CubeSpherePoint3, CubeSpherePoint3, double>? fastPositionNormalEvaluator,
        out CubeSpherePoint3 displaced)
    {
        displaced = default;
        if (fastPositionNormalEvaluator is not null)
        {
            if (!CubeSphereChart.TryEvaluateGnomonicPositionNormal(face, Math.Tan(alpha), Math.Tan(beta), center, radius, out CubeSpherePoint3 pos, out CubeSpherePoint3 unitN))
            {
                return false;
            }

            double dFast = fastPositionNormalEvaluator(pos, unitN);
            double rFast = radius + dFast;
            if (!double.IsFinite(dFast) || !double.IsFinite(rFast) || !(rFast > 0.0))
            {
                return false;
            }

            displaced = pos + (unitN * dFast);
            return displaced.IsFinite;
        }

        if (fullSampleEvaluator is null ||
            !CubeSphereChart.TryEvaluate(face, alpha, beta, center, radius, out CubeSphereSample s))
        {
            return false;
        }

        double d = fullSampleEvaluator(s);
        double displacedRadius = radius + d;
        if (!double.IsFinite(d) || !double.IsFinite(displacedRadius) || !(displacedRadius > 0.0))
        {
            return false;
        }

        displaced = CubeSphereSphericalTriangle.EvaluateDisplacedTarget(in s, d);
        return displaced.IsFinite;
    }

    internal static bool TryEvaluateTriangleVectorError7(
        CubeSphereFace face,
        (double Alpha, double Beta) p0,
        (double Alpha, double Beta) p1,
        (double Alpha, double Beta) p2,
        CubeSpherePoint3 v0,
        CubeSpherePoint3 v1,
        CubeSpherePoint3 v2,
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSphereSample, double>? fullSampleEvaluator,
        Func<CubeSpherePoint3, CubeSpherePoint3, double>? fastPositionNormalEvaluator,
        double vectorErrorTolerance,
        CubeSphereTriangleDemandEvaluator? demandEvaluator,
        out double measuredVectorError,
        out double refineScore)
    {
        measuredVectorError = 0.0;
        refineScore = 0.0;
        double u0 = Math.Tan(p0.Alpha);
        double v0g = Math.Tan(p0.Beta);
        double u1 = Math.Tan(p1.Alpha);
        double v1g = Math.Tan(p1.Beta);
        double u2 = Math.Tan(p2.Alpha);
        double v2g = Math.Tan(p2.Beta);

        // Seed observed displacement bracket with the 3 exact vertex radial displacements (R+D > 0)
        // so affine ramps attain their extrema at triangle corners and do not trigger false range splits.
        double dVert0 = v0.DistanceTo(center) - radius;
        double dVert1 = v1.DistanceTo(center) - radius;
        double dVert2 = v2.DistanceTo(center) - radius;
        double observedMinD = Math.Min(dVert0, Math.Min(dVert1, dVert2));
        double observedMaxD = Math.Max(dVert0, Math.Max(dVert1, dVert2));

        for (int i = 0; i < TriangleErrorSampleWeights7.Length; i++)
        {
            (double w0, double w1, double w2) = TriangleErrorSampleWeights7[i];
            double u = (u0 * w0) + (u1 * w1) + (u2 * w2);
            double v = (v0g * w0) + (v1g * w1) + (v2g * w2);

            CubeSpherePoint3 targetPhi;
            double d;
            if (fastPositionNormalEvaluator is not null)
            {
                if (!CubeSphereChart.TryEvaluateGnomonicPositionNormal(face, u, v, center, radius, out CubeSpherePoint3 pos, out CubeSpherePoint3 unitN))
                {
                    return false;
                }

                d = fastPositionNormalEvaluator(pos, unitN);
                double displacedRadius = radius + d;
                if (!double.IsFinite(d) || !double.IsFinite(displacedRadius) || !(displacedRadius > 0.0))
                {
                    return false;
                }

                targetPhi = pos + (unitN * d);
            }
            else
            {
                if (fullSampleEvaluator is null ||
                    !CubeSphereChart.TryEvaluateGnomonic(face, u, v, center, radius, out CubeSphereSample sample))
                {
                    return false;
                }

                d = fullSampleEvaluator(sample);
                double displacedRadius = radius + d;
                if (!double.IsFinite(d) || !double.IsFinite(displacedRadius) || !(displacedRadius > 0.0))
                {
                    return false;
                }

                targetPhi = CubeSphereSphericalTriangle.EvaluateDisplacedTarget(in sample, d);
            }

            if (d < observedMinD) observedMinD = d;
            if (d > observedMaxD) observedMaxD = d;

            double err = CubeSphereSphericalTriangle.ComputeTriangleVectorError(targetPhi, v0, v1, v2, w0, w1, w2);
            if (!double.IsFinite(err))
            {
                return false;
            }

            if (err > measuredVectorError)
            {
                measuredVectorError = err;
            }
        }

        refineScore = measuredVectorError;
        if (demandEvaluator is not null && measuredVectorError <= vectorErrorTolerance)
        {
            if (!demandEvaluator(
                    face,
                    (u0, v0g),
                    (u1, v1g),
                    (u2, v2g),
                    v0,
                    v1,
                    v2,
                    observedMinD,
                    observedMaxD,
                    measuredVectorError,
                    out double witnessErr,
                    out double hintErr) ||
                !double.IsFinite(witnessErr) || !double.IsFinite(hintErr))
            {
                return false;
            }

            if (witnessErr > measuredVectorError)
            {
                measuredVectorError = witnessErr;
            }

            refineScore = Math.Max(measuredVectorError, hintErr);
        }

        return true;
    }

    internal static bool TryScoreTriangle(
        CubeSphereFace face,
        in (int A, int B, int C) tri,
        List<(double Alpha, double Beta)> paramList,
        List<CubeSpherePoint3> posList,
        CubeSpherePoint3 center,
        double radius,
        Func<CubeSphereSample, double> displacementEvaluator,
        double vectorErrorTolerance,
        CubeSphereTriangleDemandEvaluator? demandEvaluator,
        out double measured,
        out double score) =>
        TryEvaluateTriangleVectorError7(
            face,
            paramList[tri.A], paramList[tri.B], paramList[tri.C],
            posList[tri.A], posList[tri.B], posList[tri.C],
            center, radius, displacementEvaluator, null,
            vectorErrorTolerance, demandEvaluator,
            out measured, out score);

    internal static bool TryComputeUnitNormalMidpoint(
        CubeSphereFace face,
        (double Alpha, double Beta) p0,
        (double Alpha, double Beta) p1,
        out CubeSpherePoint3 midUnitNormal)
    {
        midUnitNormal = default;
        var origin = new CubeSpherePoint3(0.0, 0.0, 0.0);
        if (!CubeSphereChart.TryEvaluateGnomonicPositionNormal(face, Math.Tan(p0.Alpha), Math.Tan(p0.Beta), origin, 1.0, out _, out CubeSpherePoint3 n0) ||
            !CubeSphereChart.TryEvaluateGnomonicPositionNormal(face, Math.Tan(p1.Alpha), Math.Tan(p1.Beta), origin, 1.0, out _, out CubeSpherePoint3 n1))
        {
            return false;
        }

        CubeSpherePoint3 sum = n0 + n1;
        double len = sum.Length;
        if (!(len > 0.0) || !double.IsFinite(len))
        {
            return false;
        }

        midUnitNormal = sum * (1.0 / len);
        return midUnitNormal.IsFinite;
    }

    internal static bool TryComputeChartEdgeMidpoint(
        CubeSphereFace face,
        (double Alpha, double Beta) p0,
        (double Alpha, double Beta) p1,
        out double midAlpha,
        out double midBeta)
    {
        midAlpha = 0.0;
        midBeta = 0.0;
        if (!TryComputeUnitNormalMidpoint(face, p0, p1, out CubeSpherePoint3 midN))
        {
            return false;
        }

        return CubeSphereChart.TryProjectOntoFace(face, midN, out midAlpha, out midBeta);
    }

    private static (int U, int V) SelectLongestEdge3D(int a, int b, int c, List<CubeSpherePoint3> posList)
    {
        double dab = (posList[a] - posList[b]).LengthSquared;
        double dbc = (posList[b] - posList[c]).LengthSquared;
        double dca = (posList[c] - posList[a]).LengthSquared;
        if (dab >= dbc && dab >= dca) return (a, b);
        if (dbc >= dca) return (b, c);
        return (c, a);
    }

    private static (int Lo, int Hi) EdgeKey(int u, int v) => u < v ? (u, v) : (v, u);

    internal static void RegisterEdgeTri(
        Dictionary<(int Lo, int Hi), (int T0, int T1)> edgeToTris,
        int u,
        int v,
        int triIdx)
    {
        (int Lo, int Hi) key = EdgeKey(u, v);
        if (!edgeToTris.TryGetValue(key, out (int T0, int T1) existing))
        {
            edgeToTris[key] = (triIdx, -1);
            return;
        }

        if (existing.T0 == triIdx || existing.T1 == triIdx)
        {
            return;
        }

        edgeToTris[key] = (existing.T0, triIdx);
    }

    private static bool ReplaceEdgeTri(
        Dictionary<(int Lo, int Hi), (int T0, int T1)> edgeToTris,
        int u,
        int v,
        int oldTri,
        int newTri)
    {
        (int Lo, int Hi) key = EdgeKey(u, v);
        if (!edgeToTris.TryGetValue(key, out (int T0, int T1) existing))
        {
            return false;
        }

        if (existing.T0 == oldTri)
        {
            edgeToTris[key] = (newTri, existing.T1);
            return true;
        }

        if (existing.T1 == oldTri)
        {
            edgeToTris[key] = (existing.T0, newTri);
            return true;
        }

        return false;
    }

    internal static bool SplitTriangleAlongEdge(
        int triIdx,
        int gLo,
        int gHi,
        int gMid,
        List<(int A, int B, int C)> tris,
        Dictionary<(int Lo, int Hi), (int T0, int T1)> edgeToTris,
        out int newTriIdx)
    {
        newTriIdx = -1;
        (int a, int b, int c) = tris[triIdx];
        int gA, gB, gOpp;
        if ((a == gLo && b == gHi) || (a == gHi && b == gLo))
        {
            gA = a; gB = b; gOpp = c;
        }
        else if ((b == gLo && c == gHi) || (b == gHi && c == gLo))
        {
            gA = b; gB = c; gOpp = a;
        }
        else if ((c == gLo && a == gHi) || (c == gHi && a == gLo))
        {
            gA = c; gB = a; gOpp = b;
        }
        else
        {
            return false;
        }

        newTriIdx = tris.Count;
        tris[triIdx] = (gA, gMid, gOpp);
        tris.Add((gMid, gB, gOpp));

        if (!ReplaceEdgeTri(edgeToTris, gB, gOpp, triIdx, newTriIdx))
        {
            return false;
        }

        RegisterEdgeTri(edgeToTris, gA, gMid, triIdx);
        RegisterEdgeTri(edgeToTris, gMid, gB, newTriIdx);
        RegisterEdgeTri(edgeToTris, gMid, gOpp, triIdx);
        RegisterEdgeTri(edgeToTris, gMid, gOpp, newTriIdx);
        return true;
    }
}
