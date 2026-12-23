using System;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Triangle walk location, vertex insertion and edge-split operations on <see cref="ConformalClipTriangulation"/>.</summary>
internal static class ConformalClipVertexInserter
{
    private static bool TryLocateTriangle(
        ConformalClipTriangulation mesh,
        double px,
        double py,
        ref double pu,
        ref double pv,
        out int triIdx,
        out double outX,
        out double outY)
    {
        triIdx = -1;
        outX = px;
        outY = py;

        int curr = mesh.LastLocatedTri;
        if (curr < 0 || curr >= mesh.Tris.Count || !mesh.Tris[curr].Active)
        {
            curr = -1;
            for (int i = 0; i < mesh.Tris.Count; i++)
            {
                if (mesh.Tris[i].Active)
                {
                    curr = i;
                    break;
                }
            }
        }

        if (curr < 0)
        {
            return false;
        }

        int steps = 0;
        int maxWalkSteps = Math.Min(mesh.Tris.Count + 16, 4096);
        while (steps++ < maxWalkSteps)
        {
            ConformalClipTriangulation.Tri t = mesh.Tris[curr];
            int worstSlot = -1;
            double worstAlt = double.PositiveInfinity;
            for (int k = 0; k < 3; k++)
            {
                int u = t.GetV((k + 1) % 3);
                int v = t.GetV((k + 2) % 3);
                double len = ConformalPolygonClip2D.Hypot(mesh.Verts[v].X - mesh.Verts[u].X, mesh.Verts[v].Y - mesh.Verts[u].Y);
                double alt = len > 0.0 ? mesh.Orient2D(u, v, px, py) / len : -double.MaxValue;
                if (alt < worstAlt)
                {
                    worstAlt = alt;
                    worstSlot = k;
                }
            }

            if (worstAlt >= 0.0)
            {
                triIdx = curr;
                mesh.LastLocatedTri = curr;
                return true;
            }

            int next = t.GetN(worstSlot);
            if (next < 0 || !mesh.Tris[next].Active)
            {
                break;
            }

            curr = next;
        }

        int bestTri = -1;
        int bestWorstSlot = -1;
        double bestMinAlt = double.NegativeInfinity;
        for (int ti = 0; ti < mesh.Tris.Count; ti++)
        {
            ConformalClipTriangulation.Tri t = mesh.Tris[ti];
            if (!t.Active)
            {
                continue;
            }

            int worstSlot = -1;
            double minAlt = double.PositiveInfinity;
            for (int k = 0; k < 3; k++)
            {
                int u = t.GetV((k + 1) % 3);
                int v = t.GetV((k + 2) % 3);
                double len = ConformalPolygonClip2D.Hypot(mesh.Verts[v].X - mesh.Verts[u].X, mesh.Verts[v].Y - mesh.Verts[u].Y);
                double alt = len > 0.0 ? mesh.Orient2D(u, v, px, py) / len : -double.MaxValue;
                if (alt < minAlt)
                {
                    minAlt = alt;
                    worstSlot = k;
                }
            }

            if (minAlt > bestMinAlt)
            {
                bestMinAlt = minAlt;
                bestTri = ti;
                bestWorstSlot = worstSlot;
            }
        }

        if (bestTri < 0)
        {
            return false;
        }

        if (bestMinAlt >= 0.0)
        {
            triIdx = bestTri;
            mesh.LastLocatedTri = bestTri;
            return true;
        }

        ConformalClipTriangulation.Tri hullTri = mesh.Tris[bestTri];
        if (bestMinAlt >= -mesh.HullSnapTol && hullTri.GetN(bestWorstSlot) < 0)
        {
            int u = hullTri.GetV((bestWorstSlot + 1) % 3);
            int v = hullTri.GetV((bestWorstSlot + 2) % 3);
            (double ux, double uy, double uu, double uv) = mesh.Verts[u];
            (double vx, double vy, double vu, double vv) = mesh.Verts[v];
            double dx = vx - ux;
            double dy = vy - uy;
            double lenSq = dx * dx + dy * dy;
            double alpha = lenSq > 0.0 ? Math.Clamp(((px - ux) * dx + (py - uy) * dy) / lenSq, 0.0, 1.0) : 0.0;
            double candX = ux + alpha * dx;
            double candY = uy + alpha * dy;
            if (ConformalPolygonClip2D.Hypot(candX - px, candY - py) <= mesh.HullSnapTol)
            {
                outX = candX;
                outY = candY;
                pu = uu + alpha * (vu - uu);
                pv = uv + alpha * (vv - uv);
                triIdx = bestTri;
                mesh.LastLocatedTri = bestTri;
                return true;
            }
        }

        if (bestMinAlt >= -mesh.EdgeSnapTol)
        {
            triIdx = bestTri;
            mesh.LastLocatedTri = bestTri;
            return true;
        }

        return false;
    }

    internal static bool TryInsertVertex(

        ConformalClipTriangulation mesh,
        double rawX,
        double rawY,
        double rawU,
        double rawV,
        out int vertIdx,
        bool pinStation = false,
        int sourceTag = -1,
        bool isExactLoopStation = false)
    {
        vertIdx = -1;
        double pu = rawU;
        double pv = rawV;
        if (!TryLocateTriangle(mesh, rawX, rawY, ref pu, ref pv, out int triIdx, out double px, out double py))
        {
            return false;
        }

        ConformalClipTriangulation.Tri t = mesh.Tris[triIdx];
        int bestVert = -1;
        double bestDist = double.PositiveInfinity;
        for (int k = 0; k < 3; k++)
        {
            int v = t.GetV(k);
            double d = ConformalPolygonClip2D.Hypot(px - mesh.Verts[v].X, py - mesh.Verts[v].Y);
            if (d <= mesh.VertSnapTol && d < bestDist)
            {
                bestDist = d;
                bestVert = v;
            }
        }

        if (bestVert >= 0)
        {
            if (isExactLoopStation)
            {
                if (!mesh.IsPinnedStation[bestVert] && mesh.CanMoveVertexSafely(bestVert, px, py))
                {
                    mesh.Verts[bestVert] = (px, py, rawU, rawV);
                    mesh.IsPinnedStation[bestVert] = pinStation;
                    mesh.SourceLoopVertexTags[bestVert] = sourceTag;
                    mesh.CanonicalVertexStations[bestVert] = null;
                    mesh.InvalidateTrianglesTouchingVertex(bestVert);
                    vertIdx = bestVert;
                    return true;
                }

                if (bestDist == 0.0 || mesh.IsPinnedStation[bestVert])
                {
                    if (mesh.SourceLoopVertexTags[bestVert] < 0 && sourceTag >= 0)
                    {
                        mesh.SourceLoopVertexTags[bestVert] = sourceTag;
                        mesh.InvalidateTrianglesTouchingVertex(bestVert);
                    }

                    mesh.IsPinnedStation[bestVert] |= pinStation;
                    vertIdx = bestVert;
                    return true;
                }
            }
            else
            {
                mesh.IsPinnedStation[bestVert] |= pinStation;
                vertIdx = bestVert;
                return true;
            }
        }

        int edgeSplitSlot = -1;
        double edgeSplitAlpha = 0.0;
        double minEdgeAlt = double.PositiveInfinity;
        for (int k = 0; k < 3; k++)
        {
            int u = t.GetV((k + 1) % 3);
            int v = t.GetV((k + 2) % 3);
            double dx = mesh.Verts[v].X - mesh.Verts[u].X;
            double dy = mesh.Verts[v].Y - mesh.Verts[u].Y;
            double lenSq = dx * dx + dy * dy;
            if (!(lenSq > 0.0))
            {
                continue;
            }

            double len = Math.Sqrt(lenSq);
            double signedOrient = mesh.Orient2D(u, v, px, py);
            double alt = Math.Abs(signedOrient) / len;
            double alpha = ((px - mesh.Verts[u].X) * dx + (py - mesh.Verts[u].Y) * dy) / lenSq;
            if ((alt <= mesh.EdgeSnapTol || signedOrient <= 0.0) &&
                alpha > 0.0 && alpha < 1.0 &&
                alt < minEdgeAlt)
            {
                minEdgeAlt = alt;
                edgeSplitSlot = k;
                edgeSplitAlpha = alpha;
            }
        }

        if (edgeSplitSlot >= 0)
        {
            int su = t.GetV((edgeSplitSlot + 1) % 3);
            int sv = t.GetV((edgeSplitSlot + 2) % 3);
            if (isExactLoopStation && SplitEdgeSupportsExactPoint(mesh, triIdx, edgeSplitSlot, px, py))
            {
                SplitEdge(mesh, triIdx, edgeSplitSlot, px, py, rawU, rawV, isConstrainedSpoke: false, out vertIdx);
                mesh.IsPinnedStation[vertIdx] = pinStation;
                mesh.SourceLoopVertexTags[vertIdx] = sourceTag;
                return true;
            }

            double sdx = mesh.Verts[sv].X - mesh.Verts[su].X;
            double sdy = mesh.Verts[sv].Y - mesh.Verts[su].Y;
            double ex = mesh.Verts[su].X + edgeSplitAlpha * sdx;
            double ey = mesh.Verts[su].Y + edgeSplitAlpha * sdy;
            if ((ex != mesh.Verts[su].X || ey != mesh.Verts[su].Y) &&
                (ex != mesh.Verts[sv].X || ey != mesh.Verts[sv].Y))
            {
                double eu = isExactLoopStation
                    ? rawU
                    : mesh.Verts[su].U + edgeSplitAlpha * (mesh.Verts[sv].U - mesh.Verts[su].U);
                double ev = isExactLoopStation
                    ? rawV
                    : mesh.Verts[su].V + edgeSplitAlpha * (mesh.Verts[sv].V - mesh.Verts[su].V);
                SplitEdge(mesh, triIdx, edgeSplitSlot, ex, ey, eu, ev, isConstrainedSpoke: false, out vertIdx);
                mesh.IsPinnedStation[vertIdx] = pinStation;
                mesh.SourceLoopVertexTags[vertIdx] = sourceTag;
                return true;
            }
        }

        if (!(mesh.Orient2D(t.A, t.B, px, py) > 0.0) ||
            !(mesh.Orient2D(t.B, t.C, px, py) > 0.0) ||
            !(mesh.Orient2D(t.C, t.A, px, py) > 0.0))
        {
            return false;
        }

        vertIdx = mesh.AddVertex(
            px,
            py,
            isExactLoopStation ? rawU : pu,
            isExactLoopStation ? rawV : pv,
            pinStation,
            sourceTag);
        mesh.DeactivateTri(triIdx);
        int tAb = mesh.AddTri(t.A, t.B, vertIdx, -1, -1, t.N2, false, false, t.B2, false, false, t.D2);
        int tBc = mesh.AddTri(t.B, t.C, vertIdx, -1, -1, t.N0, false, false, t.B0, false, false, t.D0);
        int tCa = mesh.AddTri(t.C, t.A, vertIdx, -1, -1, t.N1, false, false, t.B1, false, false, t.D1);

        ConformalClipTriangulation.Tri recAb = mesh.Tris[tAb]; recAb.N0 = tBc; recAb.N1 = tCa; mesh.Tris[tAb] = recAb;
        ConformalClipTriangulation.Tri recBc = mesh.Tris[tBc]; recBc.N0 = tCa; recBc.N1 = tAb; mesh.Tris[tBc] = recBc;
        ConformalClipTriangulation.Tri recCa = mesh.Tris[tCa]; recCa.N0 = tAb; recCa.N1 = tBc; mesh.Tris[tCa] = recCa;

        mesh.UpdateNeighborRef(t.N2, triIdx, tAb, t.A, t.B);
        mesh.UpdateNeighborRef(t.N0, triIdx, tBc, t.B, t.C);
        mesh.UpdateNeighborRef(t.N1, triIdx, tCa, t.C, t.A);

        mesh.LegalizeStack.Push((tAb, 2));
        mesh.LegalizeStack.Push((tBc, 2));
        mesh.LegalizeStack.Push((tCa, 2));
        mesh.LegalizeFromStack();
        return true;
    }

    private static bool SplitEdgeSupportsExactPoint(

        ConformalClipTriangulation mesh,int triIdx, int oppSlot, double px, double py)
    {
        ConformalClipTriangulation.Tri ti = mesh.Tris[triIdx];
        int k = oppSlot;
        int w = ti.GetV(k);
        int u = ti.GetV((k + 1) % 3);
        int v = ti.GetV((k + 2) % 3);
        if (!(mesh.Orient2D(w, u, px, py) > 0.0))
        {
            return false;
        }

        (double vx, double vy, _, _) = mesh.Verts[v];
        (double wx, double wy, _, _) = mesh.Verts[w];
        double orientWpv = ((px - wx) * (vy - wy)) - ((py - wy) * (vx - wx));
        if (!(orientWpv > 0.0))
        {
            return false;
        }

        int nbIdx = ti.GetN(k);
        if (nbIdx >= 0 && mesh.Tris[nbIdx].Active)
        {
            ConformalClipTriangulation.Tri nb = mesh.Tris[nbIdx];
            int m = nb.FindOppositeEdgeSlot(v, u);
            if (m >= 0)
            {
                int wN = nb.GetV(m);
                if (!(mesh.Orient2D(wN, v, px, py) > 0.0))
                {
                    return false;
                }

                (double ux, double uy, _, _) = mesh.Verts[u];
                (double wnx, double wny, _, _) = mesh.Verts[wN];
                double orientWnPu = ((px - wnx) * (uy - wny)) - ((py - wny) * (ux - wnx));
                if (!(orientWnPu > 0.0))
                {
                    return false;
                }
            }
        }

        return true;
    }

    internal static void SplitEdge(

        ConformalClipTriangulation mesh,
        int triIdx,
        int oppSlot,
        double px,
        double py,
        double pu,
        double pv,
        bool isConstrainedSpoke,
        out int newVert)
    {
        ConformalClipTriangulation.Tri ti = mesh.Tris[triIdx];
        int k = oppSlot;
        int k1 = (k + 1) % 3;
        int k2 = (k + 2) % 3;
        int w = ti.GetV(k);
        int u = ti.GetV(k1);
        int v = ti.GetV(k2);

        int nbIdx = ti.GetN(k);
        bool hasB = ti.GetB(k);
        bool hasD = ti.GetD(k);

        int nVw = ti.GetN(k1); bool bVw = ti.GetB(k1); bool dVw = ti.GetD(k1);
        int nWu = ti.GetN(k2); bool bWu = ti.GetB(k2); bool dWu = ti.GetD(k2);

        newVert = mesh.AddVertex(px, py, pu, pv);
        mesh.DeactivateTri(triIdx);

        int t2 = -1;
        int t3 = -1;
        int wN = -1;
        int nUwN = -1; bool bUwN = false; bool dUwN = false;
        int nWNv = -1; bool bWNv = false; bool dWNv = false;

        if (nbIdx >= 0 && mesh.Tris[nbIdx].Active)
        {
            ConformalClipTriangulation.Tri nb = mesh.Tris[nbIdx];
            int m = nb.FindOppositeEdgeSlot(v, u);
            if (m >= 0)
            {
                int m1 = (m + 1) % 3;
                int m2 = (m + 2) % 3;
                wN = nb.GetV(m);
                nUwN = nb.GetN(m1); bUwN = nb.GetB(m1); dUwN = nb.GetD(m1);
                nWNv = nb.GetN(m2); bWNv = nb.GetB(m2); dWNv = nb.GetD(m2);
                mesh.DeactivateTri(nbIdx);
            }
            else
            {
                nbIdx = -1;
            }
        }
        else
        {
            nbIdx = -1;
        }

        int t0 = mesh.AddTri(w, u, newVert, -1, -1, nWu, hasB, isConstrainedSpoke, bWu, hasD, false, dWu);
        int t1 = mesh.AddTri(w, newVert, v, -1, nVw, t0, hasB, bVw, isConstrainedSpoke, hasD, dVw, false);
        ConformalClipTriangulation.Tri rec0 = mesh.Tris[t0]; rec0.N1 = t1; mesh.Tris[t0] = rec0;

        if (nbIdx >= 0)
        {
            t2 = mesh.AddTri(wN, newVert, u, t0, nUwN, -1, hasB, bUwN, false, hasD, dUwN, false);
            t3 = mesh.AddTri(wN, v, newVert, t1, t2, nWNv, hasB, false, bWNv, hasD, false, dWNv);

            ConformalClipTriangulation.Tri r0 = mesh.Tris[t0]; r0.N0 = t2; mesh.Tris[t0] = r0;
            ConformalClipTriangulation.Tri r1 = mesh.Tris[t1]; r1.N0 = t3; mesh.Tris[t1] = r1;
            ConformalClipTriangulation.Tri r2 = mesh.Tris[t2]; r2.N2 = t3; mesh.Tris[t2] = r2;

            mesh.UpdateNeighborRef(nUwN, nbIdx, t2, u, wN);
            mesh.UpdateNeighborRef(nWNv, nbIdx, t3, wN, v);
        }

        mesh.UpdateNeighborRef(nWu, triIdx, t0, w, u);
        mesh.UpdateNeighborRef(nVw, triIdx, t1, v, w);

        mesh.LegalizeStack.Push((t0, 2));
        mesh.LegalizeStack.Push((t1, 1));
        if (t2 >= 0) mesh.LegalizeStack.Push((t2, 1));
        if (t3 >= 0) mesh.LegalizeStack.Push((t3, 2));
        mesh.LegalizeFromStack();
    }
}
