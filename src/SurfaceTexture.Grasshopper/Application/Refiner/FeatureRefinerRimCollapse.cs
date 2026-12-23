using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Feature-preserving half-edge collapse pass.</summary>
internal static class FeatureRefinerRimCollapse
{
    internal static int RunFeaturePreservingCollapsePass(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<int> topoGroup,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        double absHeight,
        double minPeriod,
        double documentTolerance,
        bool allowBevelStripCollapse,
        int maxPasses)
    {
        int vertCount = pos.Count;
        if (vertCount == 0 || tris.Count < 8)
        {
            return 0;
        }

        var vertSamples = new double[vertCount];
        var vertValid = new bool[vertCount];
        for (int v = 0; v < vertCount; v++)
        {
            if (FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, pos[v], norm[v], out double s))
            {
                vertSamples[v] = s;
                vertValid[v] = true;
            }
        }

        FeatureRefinerMeshBuilder.BuildVertexTopologyState(
            tris,
            pos,
            norm,
            topoGroup,
            out int[] vTriOffsets,
            out int[] vTriFlat,
            out bool[] vEligible);

        var triAlive = new bool[tris.Count];
        Array.Fill(triAlive, true);
        var vTris = new List<int>[vertCount];
        for (int v = 0; v < vertCount; v++)
        {
            int count = vTriOffsets[v + 1] - vTriOffsets[v];
            var list = new List<int>(count);
            for (int k = vTriOffsets[v]; k < vTriOffsets[v + 1]; k++)
            {
                list.Add(vTriFlat[k]);
            }

            vTris[v] = list;
        }

        // Identify rim chains (foot & crest) so Type A never collapses across a rim and
        // Type B collapses collinear intermediate vertices along straight bevel rims.
        var rimEdges = new Dictionary<ulong, byte>(tris.Count / 8 + 64, EdgeKeyComparer.Instance);
        for (int t = 0; t < tris.Count; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tr = tris[t];
            void MarkRimEdge(int a, int b, int opp)
            {
                if (!vertValid[a] || !vertValid[b] || !vertValid[opp])
                {
                    return;
                }

                double sa = vertSamples[a];
                double sb = vertSamples[b];
                if (Math.Abs(sa - sb) > 0.055)
                {
                    return;
                }

                double mid = 0.5 * (sa + sb);
                double so = vertSamples[opp];
                if (so - mid >= 0.18)
                {
                    ulong k = FeatureRefinerMeshBuilder.CanonicalKey(a, b);
                    rimEdges[k] = (byte)((rimEdges.TryGetValue(k, out byte prev) ? prev : 0) | 1);
                }
                else if (mid - so >= 0.18)
                {
                    ulong k = FeatureRefinerMeshBuilder.CanonicalKey(a, b);
                    rimEdges[k] = (byte)((rimEdges.TryGetValue(k, out byte prev) ? prev : 0) | 2);
                }
            }

            MarkRimEdge(tr.V0, tr.V1, tr.V2);
            MarkRimEdge(tr.V1, tr.V2, tr.V0);
            MarkRimEdge(tr.V2, tr.V0, tr.V1);
        }

        var footCount = new int[vertCount];
        var footN0 = new int[vertCount];
        var footN1 = new int[vertCount];
        var crestCount = new int[vertCount];
        var crestN0 = new int[vertCount];
        var crestN1 = new int[vertCount];

        foreach (KeyValuePair<ulong, byte> kv in rimEdges)
        {
            int u = (int)(kv.Key & 0xFFFFFFFF);
            int w = (int)(kv.Key >> 32);
            byte kind = kv.Value;
            if ((kind & 1) != 0)
            {
                FeatureRefinerHalfEdgeQef.AddRimNbr(u, w, footCount, footN0, footN1);
                FeatureRefinerHalfEdgeQef.AddRimNbr(w, u, footCount, footN0, footN1);
            }

            if ((kind & 2) != 0)
            {
                FeatureRefinerHalfEdgeQef.AddRimNbr(u, w, crestCount, crestN0, crestN1);
                FeatureRefinerHalfEdgeQef.AddRimNbr(w, u, crestCount, crestN0, crestN1);
            }
        }

        double maxPlateauEdge = minPeriod * 0.16;
        double maxRimEdge = minPeriod * 0.10;
        double flatBand = Math.Max(0.005, documentTolerance * 1.5 / Math.Max(1.0, absHeight));
        double maxChordOffset = Math.Max(documentTolerance * 4.0, 0.015);
        double cadSagittaTol = Math.Max(documentTolerance * 5.0, absHeight * 0.004);

        int passesExecuted = 0;
        for (int pass = 0; pass < maxPasses; pass++)
        {
            int collapsedThisPass = 0;
            for (int u = 0; u < vertCount; u++)
            {
                if (!vEligible[u] || !vertValid[u] || vTris[u].Count < 4)
                {
                    continue;
                }

                bool onFoot = footCount[u] == 2 && crestCount[u] == 0;
                bool onCrest = crestCount[u] == 2 && footCount[u] == 0;
                bool noRim = footCount[u] == 0 && crestCount[u] == 0;

                if (allowBevelStripCollapse && (onFoot || onCrest))
                {
                    int nA = onFoot ? footN0[u] : crestN0[u];
                    int nB = onFoot ? footN1[u] : crestN1[u];
                    if (nA == nB || !vertValid[nA] || !vertValid[nB])
                    {
                        continue;
                    }

                    double chordDist = pos[nA].DistanceTo(pos[nB]);
                    if (chordDist > maxRimEdge || chordDist <= documentTolerance * 2.0)
                    {
                        continue;
                    }

                    if ((norm[nA] * norm[nB]) < 0.9998 || (norm[u] * norm[nA]) < 0.9998)
                    {
                        continue;
                    }

                    double maxChordNorm = Math.Sqrt(Math.Max(0.0, 2.0 * (1.0 - Math.Min(1.0, norm[nA] * norm[nB]))));
                    if (0.125 * maxChordNorm * chordDist > cadSagittaTol)
                    {
                        continue;
                    }

                    if (!FeatureRefinerRimChains.ComputeTangentTurnCos(pos[nA], pos[u], pos[nB], norm[u], documentTolerance, out double cosTurn) ||
                        cosTurn < 0.9996)
                    {
                        continue;
                    }

                    Vector3d ab = pos[nB] - pos[nA];
                    Vector3d abDir = ab / chordDist;
                    Vector3d rel = pos[u] - pos[nA];
                    double perpDist = (rel - (abDir * Vector3d.Multiply(rel, abDir))).Length;
                    if (perpDist > maxChordOffset)
                    {
                        continue;
                    }

                    Point3d rimMid = 0.5 * (pos[nA] + pos[nB]);
                    if (!FeatureRefinerTextureAnalysis.TrySamplePoint(placement, processedField, rimMid, norm[u], out double sMid) ||
                        Math.Abs(sMid - vertSamples[u]) > 0.025)
                    {
                        continue;
                    }

                    int targetV = pos[u].DistanceToSquared(pos[nA]) <= pos[u].DistanceToSquared(pos[nB]) ? nA : nB;
                    int otherV = targetV == nA ? nB : nA;
                    if (FeatureRefinerHalfEdgeQef.TryCollapseHalfEdge(
                            u,
                            targetV,
                            maxEdgeLen: maxRimEdge,
                            requireMidpointFlat: false,
                            isCollinearRimCollapse: true,
                            flatRef: vertSamples[u],
                            absHeight,
                            tris,
                            triAlive,
                            vTris,
                            pos,
                            norm,
                            vertSamples,
                            placement,
                            processedField))
                    {
                        if (onFoot)
                        {
                            ReplaceRimNbr(targetV, u, otherV, footCount, footN0, footN1);
                            ReplaceRimNbr(otherV, u, targetV, footCount, footN0, footN1);
                        }
                        else
                        {
                            ReplaceRimNbr(targetV, u, otherV, crestCount, crestN0, crestN1);
                            ReplaceRimNbr(otherV, u, targetV, crestCount, crestN0, crestN1);
                        }

                        vEligible[u] = false;
                        collapsedThisPass++;
                    }
                }
                else if (noRim)
                {
                    // Type A: Coplanar plateau/valley interior collapse.
                    List<int> star = vTris[u];
                    double minS = vertSamples[u];
                    double maxS = minS;
                    bool starFlat = true;
                    int bestTarget = -1;
                    double bestLenSq = double.PositiveInfinity;

                    for (int si = 0; si < star.Count; si++)
                    {
                        FeatureAwareAdaptiveRefiner.Tri tr = tris[star[si]];
                        int[] vs = { tr.V0, tr.V1, tr.V2 };
                        for (int k = 0; k < 3; k++)
                        {
                            int w = vs[k];
                            if (!vertValid[w])
                            {
                                starFlat = false;
                                break;
                            }

                            double sw = vertSamples[w];
                            if (sw < minS) minS = sw;
                            if (sw > maxS) maxS = sw;
                            if (w != u)
                            {
                                double dSq = pos[u].DistanceToSquared(pos[w]);
                                if (dSq < bestLenSq)
                                {
                                    bestLenSq = dSq;
                                    bestTarget = w;
                                }
                            }
                        }

                        if (!starFlat)
                        {
                            break;
                        }
                    }

                    if (!starFlat || bestTarget < 0 ||
                        ((maxS - minS) > flatBand && absHeight * (maxS - minS) > documentTolerance * 1.5))
                    {
                        continue;
                    }

                    if (FeatureRefinerHalfEdgeQef.TryCollapseHalfEdge(
                            u,
                            bestTarget,
                            maxEdgeLen: maxPlateauEdge,
                            requireMidpointFlat: true,
                            isCollinearRimCollapse: false,
                            flatRef: vertSamples[u],
                            absHeight,
                            tris,
                            triAlive,
                            vTris,
                            pos,
                            norm,
                            vertSamples,
                            placement,
                            processedField))
                    {
                        vEligible[u] = false;
                        collapsedThisPass++;
                    }
                }
            }

            if (collapsedThisPass == 0)
            {
                break;
            }

            passesExecuted++;
            if (collapsedThisPass < 8)
            {
                break;
            }
        }

        if (passesExecuted > 0)
        {
            int write = 0;
            for (int t = 0; t < tris.Count; t++)
            {
                if (triAlive[t])
                {
                    tris[write++] = tris[t];
                }
            }

            if (write < tris.Count)
            {
                tris.RemoveRange(write, tris.Count - write);
            }
        }

        return passesExecuted;
    }

    internal static void ReplaceRimNbr(int v, int oldNbr, int newNbr, int[] counts, int[] n0, int[] n1)
    {
        if (counts[v] <= 0)
        {
            return;
        }

        if (n0[v] == oldNbr)
        {
            n0[v] = newNbr;
        }
        else if (counts[v] >= 2 && n1[v] == oldNbr)
        {
            n1[v] = newNbr;
        }
    }
}
