using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;
using SurfaceTexture.Grasshopper.Host;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Half-edge collapse predicate, QEF corner candidate and tangent gradients.</summary>
internal static class FeatureRefinerHalfEdgeQef
{
    internal static bool TryCollapseHalfEdge(
        int u,
        int v,
        double maxEdgeLen,
        bool requireMidpointFlat,
        bool isCollinearRimCollapse,
        double flatRef,
        double absHeight,
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        bool[] triAlive,
        List<int>[] vTris,
        List<Point3d> pos,
        List<Vector3d> norm,
        double[] vertSamples,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField)
    {
        List<int> starU = vTris[u];
        List<int> starV = vTris[v];
        if (starU.Count < 4 || starV.Count < 3)
        {
            return false;
        }

        int sharedT1 = -1;
        int sharedT2 = -1;
        int oppA = -1;
        int oppB = -1;
        FeatureAwareAdaptiveRefiner.Vec4 vLambda = default;
        bool hasLambda = false;
        int refOrigFace = -1;
        int refSourceFace = -1;
        GeometrySourceSide refSourceSide = default;

        for (int i = 0; i < starU.Count; i++)
        {
            int ti = starU[i];
            if (!triAlive[ti])
            {
                continue;
            }

            FeatureAwareAdaptiveRefiner.Tri tr = tris[ti];
            if (refOrigFace < 0)
            {
                refOrigFace = tr.OrigFace;
                refSourceFace = tr.SourceFace;
                refSourceSide = tr.SourceSide;
            }
            else if (tr.OrigFace != refOrigFace || tr.SourceFace != refSourceFace || tr.SourceSide != refSourceSide)
            {
                return false;
            }

            bool hasV = tr.V0 == v || tr.V1 == v || tr.V2 == v;
            if (!hasV)
            {
                continue;
            }

            if (!hasLambda)
            {
                vLambda = tr.V0 == v ? tr.L0 : (tr.V1 == v ? tr.L1 : tr.L2);
                hasLambda = true;
            }

            int opp = (tr.V0 != u && tr.V0 != v) ? tr.V0 : ((tr.V1 != u && tr.V1 != v) ? tr.V1 : tr.V2);
            if (sharedT1 < 0)
            {
                sharedT1 = ti;
                oppA = opp;
            }
            else if (sharedT2 < 0)
            {
                sharedT2 = ti;
                oppB = opp;
            }
            else
            {
                return false;
            }
        }

        if (sharedT1 < 0 || sharedT2 < 0 || oppA < 0 || oppB < 0 || oppA == oppB || !hasLambda)
        {
            return false;
        }

        if (vTris[oppA].Count < 4 || vTris[oppB].Count < 4)
        {
            return false;
        }

        // Exact Link Condition: Neighbors(u) intersect Neighbors(v) must equal { oppA, oppB }.
        var nbrsU = new HashSet<int>(starU.Count + 2);
        for (int i = 0; i < starU.Count; i++)
        {
            int ti = starU[i];
            if (!triAlive[ti])
            {
                continue;
            }

            FeatureAwareAdaptiveRefiner.Tri tr = tris[ti];
            if (tr.V0 != u) nbrsU.Add(tr.V0);
            if (tr.V1 != u) nbrsU.Add(tr.V1);
            if (tr.V2 != u) nbrsU.Add(tr.V2);
        }

        var commonNbrs = new HashSet<int>(4);
        for (int i = 0; i < starV.Count; i++)
        {
            int ti = starV[i];
            if (!triAlive[ti])
            {
                continue;
            }

            FeatureAwareAdaptiveRefiner.Tri tr = tris[ti];
            if (tr.V0 != v && nbrsU.Contains(tr.V0)) commonNbrs.Add(tr.V0);
            if (tr.V1 != v && nbrsU.Contains(tr.V1)) commonNbrs.Add(tr.V1);
            if (tr.V2 != v && nbrsU.Contains(tr.V2)) commonNbrs.Add(tr.V2);
        }

        if (commonNbrs.Count != 2 || !commonNbrs.Contains(oppA) || !commonNbrs.Contains(oppB))
        {
            return false;
        }

        double maxEdgeSq = maxEdgeLen * maxEdgeLen;
        double minNormalDot = isCollinearRimCollapse ? 0.9998 : 0.9995;
        double baseMinQuality = isCollinearRimCollapse ? 0.08 : 0.14;
        double minAngleDeg = isCollinearRimCollapse ? 3.05 : 5.0;
        double dispMinQuality = isCollinearRimCollapse ? 0.07 : 0.10;
        Point3d pv = pos[v];
        Point3d dv3 = pv + (norm[v] * (absHeight * vertSamples[v]));
        Vector3d refN = norm[v];

        for (int i = 0; i < starU.Count; i++)
        {
            int ti = starU[i];
            if (!triAlive[ti] || ti == sharedT1 || ti == sharedT2)
            {
                continue;
            }

            FeatureAwareAdaptiveRefiner.Tri tr = tris[ti];
            int p = tr.V0 == u ? tr.V1 : (tr.V1 == u ? tr.V2 : tr.V0);
            int q = tr.V0 == u ? tr.V2 : (tr.V1 == u ? tr.V0 : tr.V1);
            if (p == v || q == v || p == q)
            {
                return false;
            }

            if ((norm[p] * refN) < minNormalDot || (norm[q] * refN) < minNormalDot)
            {
                return false;
            }

            Point3d pp = pos[p];
            Point3d pq = pos[q];
            if (pv.DistanceToSquared(pp) > maxEdgeSq ||
                pv.DistanceToSquared(pq) > maxEdgeSq ||
                pp.DistanceToSquared(pq) > maxEdgeSq)
            {
                return false;
            }

            if (!FeatureRefinerStarCommit.IsWellShapedPositiveTri(pv, pp, pq, refN, minQuality: baseMinQuality, out _) ||
                MinTriangleAngleDeg(pv, pp, pq) < minAngleDeg)
            {
                return false;
            }

            if (requireMidpointFlat)
            {
                Point3d midP = 0.5 * (pv + pp);
                Point3d midQ = 0.5 * (pv + pq);
                if (!FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, midP, refN, out double smp) ||
                    !FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, midQ, refN, out double smq) ||
                    Math.Abs(smp - flatRef) > 0.012 ||
                    Math.Abs(smq - flatRef) > 0.012)
                {
                    return false;
                }
            }

            // 3D displaced triangle orientation & quality safety check.
            Point3d du3 = pos[u] + (norm[u] * (absHeight * vertSamples[u]));
            Point3d dp3 = pp + (norm[p] * (absHeight * vertSamples[p]));
            Point3d dq3 = pq + (norm[q] * (absHeight * vertSamples[q]));
            Vector3d origCross3 = Vector3d.CrossProduct(dp3 - du3, dq3 - du3);
            if (FeatureRefinerStarCommit.TryUnitize(ref origCross3) &&
                !FeatureRefinerStarCommit.IsWellShapedPositiveTri(dv3, dp3, dq3, origCross3, minQuality: dispMinQuality, out _))
            {
                return false;
            }
        }

        // Commit collapse u -> v.
        triAlive[sharedT1] = false;
        triAlive[sharedT2] = false;
        vTris[v].Remove(sharedT1);
        vTris[v].Remove(sharedT2);
        vTris[oppA].Remove(sharedT1);
        vTris[oppA].Remove(sharedT2);
        vTris[oppB].Remove(sharedT1);
        vTris[oppB].Remove(sharedT2);

        for (int i = 0; i < starU.Count; i++)
        {
            int ti = starU[i];
            if (!triAlive[ti])
            {
                continue;
            }

            FeatureAwareAdaptiveRefiner.Tri tr = tris[ti];
            if (tr.V0 == u) { tr.V0 = v; tr.L0 = vLambda; }
            if (tr.V1 == u) { tr.V1 = v; tr.L1 = vLambda; }
            if (tr.V2 == u) { tr.V2 = v; tr.L2 = vLambda; }
            tris[ti] = tr;
            vTris[v].Add(ti);
        }

        starU.Clear();
        return true;
    }

    internal static double MinTriangleAngleDeg(Point3d a, Point3d b, Point3d c)
    {
        double la = b.DistanceTo(c);
        double lb = c.DistanceTo(a);
        double lc = a.DistanceTo(b);
        if (la <= 1e-12 || lb <= 1e-12 || lc <= 1e-12)
        {
            return 0.0;
        }

        double cosA = Math.Clamp(((lb * lb) + (lc * lc) - (la * la)) / (2.0 * lb * lc), -1.0, 1.0);
        double cosB = Math.Clamp(((la * la) + (lc * lc) - (lb * lb)) / (2.0 * la * lc), -1.0, 1.0);
        double cosC = Math.Clamp(((la * la) + (lb * lb) - (lc * lc)) / (2.0 * la * lb), -1.0, 1.0);
        double minRad = Math.Min(Math.Acos(cosA), Math.Min(Math.Acos(cosB), Math.Acos(cosC)));
        return minRad * (180.0 / Math.PI);
    }

    internal static bool TryComputeCornerQefCandidate(
        Point3d pv,
        Point3d pa,
        Point3d pb,
        Vector3d nRef,
        double targetIso,
        double minSegLen,
        double documentTolerance,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        out Point3d pCand)
    {
        pCand = pv;
        Vector3d seed = Math.Abs(nRef.X) < 0.9 ? Vector3d.XAxis : Vector3d.YAxis;
        Vector3d tU = Vector3d.CrossProduct(seed, nRef);
        if (!FeatureRefinerStarCommit.TryUnitize(ref tU))
        {
            return false;
        }

        Vector3d tV = Vector3d.CrossProduct(nRef, tU);
        double hStep = Math.Max(documentTolerance * 2.0, 0.08 * minSegLen);

        Point3d mA = 0.5 * (pa + pv);
        Point3d mB = 0.5 * (pb + pv);
        if (!TrySampleTangentGradient(mA, nRef, tU, tV, hStep, placement, processedField, out double sMA, out double gAu, out double gAv, out double lenGA) ||
            !TrySampleTangentGradient(mB, nRef, tU, tV, hStep, placement, processedField, out double sMB, out double gBu, out double gBv, out double lenGB))
        {
            return false;
        }

        double maxShift = 0.25 * minSegLen;
        Vector3d relA = mA - pv;
        Vector3d relB = mB - pv;
        double offsetA = Math.Clamp((targetIso - sMA) / lenGA, -maxShift, maxShift);
        double offsetB = Math.Clamp((targetIso - sMB) / lenGB, -maxShift, maxShift);

        double bA = (gAu * (relA * tU)) + (gAv * (relA * tV)) + offsetA;
        double bB = (gBu * (relB * tU)) + (gBv * (relB * tV)) + offsetB;

        // A's diagonal is gradient-squared, so the damping term must share that unit: an absolute 0.04 would
        // damp a strong gradient arbitrarily (or vanish on a weak one) and, on a degenerate star with nearly
        // parallel flanks, collapse the solve into a tangential slide. 4% of the gradient energy keeps the
        // same relative regularisation at every gradient scale.
        const double regFraction = 0.04;
        double gradEnergy = (gAu * gAu) + (gAv * gAv) + (gBu * gBu) + (gBv * gBv);
        double reg = regFraction * gradEnergy;
        if (!TrySolveQefNormalEquations(gAu, gAv, gBu, gBv, bA, bB, reg, out double du, out double dv))
        {
            return false;
        }

        double mag = Math.Sqrt((du * du) + (dv * dv));
        if (mag > maxShift && mag > 1e-18)
        {
            double s = maxShift / mag;
            du *= s;
            dv *= s;
        }

        pCand = pv + (tU * du) + (tV * dv);
        return pCand.IsValid;
    }

    /// <summary>
    /// Solves the 2x2 normal equations <c>(G^T G + regularisation I) x = G^T b</c> for the two
    /// tangent-plane constraints <c>gA dot x = bA</c> and <c>gB dot x = bB</c>, where the matrix rows
    /// are the gradients <c>(gAu, gAv)</c> and <c>(gBu, gBv)</c>. Returns false when the system is singular.
    /// </summary>
    internal static bool TrySolveQefNormalEquations(
        double gAu,
        double gAv,
        double gBu,
        double gBv,
        double bA,
        double bB,
        double regularisation,
        out double du,
        out double dv)
    {
        du = 0.0;
        dv = 0.0;
        double a00 = (gAu * gAu) + (gBu * gBu) + regularisation;
        // G^T G entry (u,v) is column u dot column v. The row dot (gAu*gBu + gAv*gBv) would be G G^T.
        double a01 = (gAu * gAv) + (gBu * gBv);
        double a11 = (gAv * gAv) + (gBv * gBv) + regularisation;
        double rhs0 = (gAu * bA) + (gBu * bB);
        double rhs1 = (gAv * bA) + (gBv * bB);

        double det = (a00 * a11) - (a01 * a01);
        if (!double.IsFinite(det) || det <= 1e-18)
        {
            return false;
        }

        double u = ((a11 * rhs0) - (a01 * rhs1)) / det;
        double v = ((-a01 * rhs0) + (a00 * rhs1)) / det;
        if (!double.IsFinite(u) || !double.IsFinite(v))
        {
            return false;
        }

        du = u;
        dv = v;
        return true;
    }

    internal static bool TrySampleTangentGradient(
        Point3d p,
        Vector3d nRef,
        Vector3d tU,
        Vector3d tV,
        double hStep,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        out double sCenter,
        out double nu,
        out double nv,
        out double gradMag)
    {
        nu = 0.0;
        nv = 0.0;
        gradMag = 0.0;
        if (!FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, p, nRef, out sCenter) ||
            !FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, p + (tU * hStep), nRef, out double suPos) ||
            !FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, p - (tU * hStep), nRef, out double suNeg) ||
            !FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, p + (tV * hStep), nRef, out double svPos) ||
            !FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, p - (tV * hStep), nRef, out double svNeg))
        {
            return false;
        }

        double inv2h = 0.5 / hStep;
        double gu = (suPos - suNeg) * inv2h;
        double gv = (svPos - svNeg) * inv2h;
        gradMag = Math.Sqrt((gu * gu) + (gv * gv));
        if (!double.IsFinite(gradMag) || gradMag <= 1e-8)
        {
            return false;
        }

        nu = gu / gradMag;
        nv = gv / gradMag;
        return true;
    }

    internal static void AddRimNbr(int v, int nbr, int[] counts, int[] n0, int[] n1)
    {
        int c = counts[v];
        if (c == 0)
        {
            n0[v] = nbr;
        }
        else if (c == 1)
        {
            n1[v] = nbr;
        }

        counts[v] = c + 1;
    }
}
