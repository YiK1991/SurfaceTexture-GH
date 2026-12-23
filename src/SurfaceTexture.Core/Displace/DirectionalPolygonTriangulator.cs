using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Monotone and ear-clipping triangulation for simple directional polygons.</summary>
internal static class DirectionalPolygonTriangulator
{
    internal static void TriangulateSimplePolygon(
        List<int> rawRing,
        List<byte>? rawRoles,
        List<(double U, double V)> uvList,
        int fieldW,
        int fieldH,
        double domainArea,
        List<DemandMeshTriangle> triangles)
    {
        var active = new List<int>(rawRing.Count);
        var roles = rawRoles is not null ? new List<byte>(rawRing.Count) : null;
        for (int i = 0; i < rawRing.Count; i++)
        {
            int vi = rawRing[i];
            if (active.Count == 0 || active[^1] != vi)
            {
                active.Add(vi);
                roles?.Add(rawRoles![i]);
            }
            else if (roles is not null && rawRoles![i] == 0)
            {
                roles[^1] = 0;
            }
        }

        if (active.Count > 1 && active[0] == active[^1])
        {
            if (roles is not null && roles[^1] == 0)
            {
                roles[0] = 0;
            }

            active.RemoveAt(active.Count - 1);
            roles?.RemoveAt(roles.Count - 1);
        }

        bool removed;
        do
        {
            removed = false;
            for (int i = 0; i < active.Count && active.Count >= 3; i++)
            {
                int m = active.Count;
                int prev = active[(i + m - 1) % m];
                int next = active[(i + 1) % m];
                if (prev == next)
                {
                    active.RemoveAt(i);
                    roles?.RemoveAt(i);
                    removed = true;
                    break;
                }
            }
        }
        while (removed);

        if (active.Count < 3) return;

        // Split any pinched figure-8 loop sharing a repeated vertex into independent simple loops.
        for (int i = 0; i < active.Count; i++)
        {
            for (int j = i + 2; j < active.Count; j++)
            {
                if (i == 0 && j == active.Count - 1) continue;
                if (active[i] == active[j])
                {
                    int len1 = j - i;
                    var loop1 = new List<int>(len1);
                    var roles1 = roles is not null ? new List<byte>(len1) : null;
                    for (int k = i; k < j; k++)
                    {
                        loop1.Add(active[k]);
                        roles1?.Add(roles![k]);
                    }

                    int len2 = active.Count - len1;
                    var loop2 = new List<int>(len2);
                    var roles2 = roles is not null ? new List<byte>(len2) : null;
                    for (int k = j; k < active.Count; k++)
                    {
                        loop2.Add(active[k]);
                        roles2?.Add(roles![k]);
                    }
                    for (int k = 0; k < i; k++)
                    {
                        loop2.Add(active[k]);
                        roles2?.Add(roles![k]);
                    }

                    TriangulateSimplePolygon(loop1, roles1, uvList, fieldW, fieldH, domainArea, triangles);
                    TriangulateSimplePolygon(loop2, roles2, uvList, fieldW, fieldH, domainArea, triangles);
                    return;
                }
            }
        }

        double signedArea2 = 0.0;
        for (int i = 0; i < active.Count; i++)
        {
            (double u0, double v0) = uvList[active[i]];
            (double u1, double v1) = uvList[active[(i + 1) % active.Count]];
            signedArea2 += (u0 * v1) - (v0 * u1);
        }

        if (Math.Abs(signedArea2) <= 1e-18 * Math.Max(1e-12, domainArea))
        {
            return;
        }

        if (signedArea2 < 0.0)
        {
            active.Reverse();
            roles?.Reverse();
        }

        if (active.Count == 3)
        {
            triangles.Add(new DemandMeshTriangle(active[0], active[1], active[2]));
            return;
        }

        double areaEps = 1e-13 * Math.Max(1e-16, Math.Abs(signedArea2));
        double containEps = 1e-12 * Math.Max(1e-16, Math.Abs(signedArea2));

        if (active.Count > 48 &&
            (TryTriangulateMonotone(active, uvList, areaEps, signedArea2, useU: true, triangles) ||
             TryTriangulateMonotone(active, uvList, areaEps, signedArea2, useU: false, triangles)))
        {
            return;
        }

        // Strip-bridge-preferring ear clipper fallback for non-monotone polygons (preferring non-degenerate areas > 2e-14).
        double minSafeEarArea = Math.Max(areaEps, 2e-14);
        while (active.Count > 3)
        {
            int m = active.Count;
            int bestBridgeIdx = -1;
            double bestBridgeLen2 = double.PositiveInfinity;
            int bestFallbackIdx = -1;
            double bestFallbackLen2 = double.PositiveInfinity;

            for (int idxCurr = 0; idxCurr < m; idxCurr++)
            {
                int idxPrev = (idxCurr + m - 1) % m;
                int idxNext = (idxCurr + 1) % m;

                (double U, double V) pPrev = uvList[active[idxPrev]];
                (double U, double V) pCurr = uvList[active[idxCurr]];
                (double U, double V) pNext = uvList[active[idxNext]];

                double cross = DirectionalPolygonMesher.Cross2D(pPrev, pCurr, pNext);
                if (cross <= minSafeEarArea) continue;
                if (!IsValidSimpleEar(active, uvList, idxPrev, idxCurr, idxNext, pPrev, pCurr, pNext, areaEps, containEps))
                {
                    continue;
                }

                double du = (pNext.U - pPrev.U) * fieldW;
                double dv = (pNext.V - pPrev.V) * fieldH;
                double diagLen2 = (du * du) + (dv * dv);

                bool isBridge = roles is null || roles[idxPrev] == 0 || roles[idxNext] == 0 || roles[idxPrev] != roles[idxNext];
                if (isBridge)
                {
                    if (diagLen2 < bestBridgeLen2)
                    {
                        bestBridgeLen2 = diagLen2;
                        bestBridgeIdx = idxCurr;
                    }
                }
                else if (diagLen2 < bestFallbackLen2)
                {
                    bestFallbackLen2 = diagLen2;
                    bestFallbackIdx = idxCurr;
                }
            }

            int pick = bestBridgeIdx >= 0 ? bestBridgeIdx : bestFallbackIdx;
            if (pick < 0)
            {
                if (minSafeEarArea > areaEps)
                {
                    minSafeEarArea = areaEps;
                    continue;
                }

                if (areaEps > 1e-18)
                {
                    areaEps *= 1e-3;
                    minSafeEarArea = areaEps;
                    containEps *= 1e-3;
                    continue;
                }

                break;
            }

            int pIdx = (pick + m - 1) % m;
            int nIdx = (pick + 1) % m;
            triangles.Add(new DemandMeshTriangle(active[pIdx], active[pick], active[nIdx]));
            active.RemoveAt(pick);
            roles?.RemoveAt(pick);
        }

        if (active.Count == 3 && DirectionalPolygonMesher.Cross2D(uvList[active[0]], uvList[active[1]], uvList[active[2]]) > 1.5e-14)
        {
            triangles.Add(new DemandMeshTriangle(active[0], active[1], active[2]));
        }
    }

    private static bool TryTriangulateMonotone(
        List<int> active,
        List<(double U, double V)> uvList,
        double areaEps,
        double expectedSignedArea2,
        bool useU,
        List<DemandMeshTriangle> output)
    {
        int m = active.Count;
        double GetA(int idx) => useU ? uvList[active[idx]].U : uvList[active[idx]].V;
        double GetB(int idx) => useU ? uvList[active[idx]].V : uvList[active[idx]].U;

        int minIdx = 0;
        int maxIdx = 0;
        for (int i = 1; i < m; i++)
        {
            double a = GetA(i);
            double b = GetB(i);
            double minA = GetA(minIdx);
            double minB = GetB(minIdx);
            if (a < minA || (a == minA && b < minB)) minIdx = i;
            double maxA = GetA(maxIdx);
            double maxB = GetB(maxIdx);
            if (a > maxA || (a == maxA && b > maxB)) maxIdx = i;
        }

        var lower = new List<int>(m);
        int cur = minIdx;
        double prevA = GetA(cur);
        lower.Add(cur);
        while (cur != maxIdx)
        {
            cur = (cur + 1) % m;
            double a = GetA(cur);
            if (a < prevA) return false;
            prevA = a;
            lower.Add(cur);
        }

        var upper = new List<int>(m);
        cur = minIdx;
        prevA = GetA(cur);
        while (true)
        {
            cur = (cur + m - 1) % m;
            double a = GetA(cur);
            if (a < prevA) return false;
            prevA = a;
            if (cur == maxIdx) break;
            upper.Add(cur);
        }

        var sorted = new List<(int ActiveIdx, bool IsLower)>(m);
        int li = 0;
        int ui = 0;
        while (li < lower.Count || ui < upper.Count)
        {
            bool takeLower;
            if (li >= lower.Count) takeLower = false;
            else if (ui >= upper.Count) takeLower = true;
            else
            {
                double la = GetA(lower[li]);
                double ua = GetA(upper[ui]);
                takeLower = la != ua ? la < ua : GetB(lower[li]) <= GetB(upper[ui]);
            }

            if (takeLower) sorted.Add((lower[li++], true));
            else sorted.Add((upper[ui++], false));
        }

        if (sorted.Count != m) return false;

        var localTris = new List<DemandMeshTriangle>(m - 2);
        var stack = new List<(int ActiveIdx, bool IsLower)>(m) { sorted[0], sorted[1] };
        double triArea2Sum = 0.0;

        double monotoneAreaEps = Math.Max(areaEps, 2e-14);
        double turnEps = areaEps;
        bool EmitOriented(int i0, int i1, int i2)
        {
            int v0 = active[i0];
            int v1 = active[i1];
            int v2 = active[i2];
            double c = DirectionalPolygonMesher.Cross2D(uvList[v0], uvList[v1], uvList[v2]);
            if (Math.Abs(c) <= monotoneAreaEps) return false;
            if (c > 0.0)
            {
                localTris.Add(new DemandMeshTriangle(v0, v1, v2));
                triArea2Sum += c;
            }
            else
            {
                localTris.Add(new DemandMeshTriangle(v0, v2, v1));
                triArea2Sum -= c;
            }

            return true;
        }

        for (int i = 2; i < sorted.Count - 1; i++)
        {
            (int idx, bool isLower) = sorted[i];
            if (isLower != stack[^1].IsLower)
            {
                (int ActiveIdx, bool IsLower) top = stack[^1];
                while (stack.Count > 1)
                {
                    int p1 = stack[^1].ActiveIdx;
                    stack.RemoveAt(stack.Count - 1);
                    int p0 = stack[^1].ActiveIdx;
                    if (!EmitOriented(idx, p0, p1)) return false;
                }

                stack.Clear();
                stack.Add(top);
                stack.Add((idx, isLower));
            }
            else
            {
                while (stack.Count >= 2)
                {
                    int p1 = stack[^1].ActiveIdx;
                    int p0 = stack[^2].ActiveIdx;
                    double turn = ((GetA(p1) - GetA(p0)) * (GetB(idx) - GetB(p0))) - ((GetB(p1) - GetB(p0)) * (GetA(idx) - GetA(p0)));
                    bool insideEar = isLower ? turn > turnEps : turn < -turnEps;
                    if (!insideEar) break;
                    if (!EmitOriented(p0, p1, idx)) return false;
                    stack.RemoveAt(stack.Count - 1);
                }

                stack.Add((idx, isLower));
            }
        }

        // Handle final vertex through the same chain/turn checks so concave end vertices never fan outside the polygon.
        int lastIdx = sorted[^1].ActiveIdx;
        if (stack.Count >= 2)
        {
            bool lastLower = stack[^1].IsLower;
            while (stack.Count >= 2)
            {
                int p1 = stack[^1].ActiveIdx;
                int p0 = stack[^2].ActiveIdx;
                double turn = ((GetA(p1) - GetA(p0)) * (GetB(lastIdx) - GetB(p0))) - ((GetB(p1) - GetB(p0)) * (GetA(lastIdx) - GetA(p0)));
                bool validEnd = lastLower ? turn > turnEps : turn < -turnEps;
                if (!validEnd) return false;
                if (!EmitOriented(p0, p1, lastIdx)) return false;
                stack.RemoveAt(stack.Count - 1);
            }
        }

        if (localTris.Count != m - 2) return false;
        if (Math.Abs(triArea2Sum - Math.Abs(expectedSignedArea2)) > 1e-10 * Math.Max(1e-12, Math.Abs(expectedSignedArea2)))
        {
            return false;
        }

        output.AddRange(localTris);
        return true;
    }

    private static bool IsValidSimpleEar(
        List<int> active,
        List<(double U, double V)> uvList,
        int idxPrev,
        int idxCurr,
        int idxNext,
        (double U, double V) pPrev,
        (double U, double V) pCurr,
        (double U, double V) pNext,
        double areaEps,
        double containEps)
    {
        int m = active.Count;
        bool hasNonCollinearRemaining = false;

        for (int k = 0; k < m; k++)
        {
            if (k == idxPrev || k == idxCurr || k == idxNext)
            {
                continue;
            }

            (double U, double V) q = uvList[active[k]];
            if (Math.Abs(DirectionalPolygonMesher.Cross2D(pPrev, pNext, q)) > areaEps)
            {
                hasNonCollinearRemaining = true;
            }

            double c1 = DirectionalPolygonMesher.Cross2D(pPrev, pCurr, q);
            double c2 = DirectionalPolygonMesher.Cross2D(pCurr, pNext, q);
            double c3 = DirectionalPolygonMesher.Cross2D(pNext, pPrev, q);
            if (c1 >= -containEps && c2 >= -containEps && c3 >= -containEps)
            {
                return false;
            }
        }

        return hasNonCollinearRemaining;
    }

    internal static bool IsStrictlyInsidePolygon(List<(double U, double V)> poly, double u, double v)
    {
        bool inside = false;
        for (int i = 0, j = poly.Count - 1; i < poly.Count; j = i++)
        {
            (double ui, double vi) = poly[i];
            (double uj, double vj) = poly[j];
            double du = ui - uj;
            double dv = vi - vj;
            double len2 = (du * du) + (dv * dv);
            if (len2 > 1e-24)
            {
                double t = (((u - uj) * du) + ((v - vj) * dv)) / len2;
                if (t >= -1e-9 && t <= 1.0 + 1e-9)
                {
                    double clampedT = Math.Clamp(t, 0.0, 1.0);
                    double pu = uj + (clampedT * du);
                    double pv = vj + (clampedT * dv);
                    if ((((u - pu) * (u - pu)) + ((v - pv) * (v - pv))) <= 1e-20)
                    {
                        return false;
                    }
                }
            }

            if (((vi > v) != (vj > v)) && (u < ((uj - ui) * (v - vi) / (vj - vi)) + ui))
            {
                inside = !inside;
            }
        }

        return inside;
    }
}
