using System;
using System.Collections.Generic;
using Rhino.Geometry;
using SurfaceTexture.Grasshopper.Core;

namespace SurfaceTexture.Grasshopper.Application;

/// <summary>Plateau diagonal flipping and contour rim smoothing passes.</summary>
internal static class FeatureRefinerRimTopology
{
    internal static int RunPlateauDiagonalFlipPass(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<int> topoGroup,
        double[] vertSamples,
        bool[] vertValid)
    {
        int triCount = tris.Count;
        var existingEdges = new HashSet<ulong>(triCount * 2, EdgeKeyComparer.Instance);
        var edgeInc = new Dictionary<ulong, (int T0, int T1, int Count)>(triCount * 2, EdgeKeyComparer.Instance);

        void RecordEdge(int u, int w, int tIdx)
        {
            ulong key = FeatureRefinerMeshBuilder.CanonicalKey(u, w);
            existingEdges.Add(key);
            if (!edgeInc.TryGetValue(key, out (int T0, int T1, int Count) cur))
            {
                edgeInc[key] = (tIdx, -1, 1);
            }
            else if (cur.Count == 1)
            {
                edgeInc[key] = (cur.T0, tIdx, 2);
            }
            else
            {
                edgeInc[key] = (cur.T0, cur.T1, cur.Count + 1);
            }
        }

        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            RecordEdge(tri.V0, tri.V1, t);
            RecordEdge(tri.V1, tri.V2, t);
            RecordEdge(tri.V2, tri.V0, t);
        }

        var triTouched = new bool[triCount];
        int flipped = 0;

        foreach (KeyValuePair<ulong, (int T0, int T1, int Count)> kv in edgeInc)
        {
            (int t1Idx, int t2Idx, int count) = kv.Value;
            if (count != 2 || triTouched[t1Idx] || triTouched[t2Idx])
            {
                continue;
            }

            FeatureAwareAdaptiveRefiner.Tri tr1 = tris[t1Idx];
            FeatureAwareAdaptiveRefiner.Tri tr2 = tris[t2Idx];
            if (tr1.OrigFace != tr2.OrigFace || tr1.SourceFace != tr2.SourceFace)
            {
                continue;
            }

            int va = (int)(kv.Key & 0xFFFFFFFF);
            int vb = (int)(kv.Key >> 32);
            if (va == vb || topoGroup[va] == topoGroup[vb])
            {
                continue;
            }

            // Orient (a, b, c) for tr1 and check tr2 carries reversed (b, a, d).
            if (!FeatureRefinerStarCommit.TryExtractEdgeRoles(tr1, va, vb, out int c, out FeatureAwareAdaptiveRefiner.Vec4 la1, out FeatureAwareAdaptiveRefiner.Vec4 lb1, out FeatureAwareAdaptiveRefiner.Vec4 lc))
            {
                if (!FeatureRefinerStarCommit.TryExtractEdgeRoles(tr1, vb, va, out c, out lb1, out la1, out lc))
                {
                    continue;
                }

                // Swap so tr1 uses directed (va -> vb -> c).
                (va, vb) = (vb, va);
                (la1, lb1) = (lb1, la1);
            }

            if (!FeatureRefinerStarCommit.TryExtractEdgeRoles(tr2, vb, va, out int d, out _, out _, out FeatureAwareAdaptiveRefiner.Vec4 ld))
            {
                continue;
            }

            if (c == d || c == va || c == vb || d == va || d == vb)
            {
                continue;
            }

            ulong newDiagKey = FeatureRefinerMeshBuilder.CanonicalKey(c, d);
            if (existingEdges.Contains(newDiagKey))
            {
                continue;
            }

            if (!vertValid[va] || !vertValid[vb] || !vertValid[c] || !vertValid[d])
            {
                continue;
            }

            double sa = vertSamples[va];
            double sb = vertSamples[vb];
            double sc = vertSamples[c];
            double sd = vertSamples[d];

            double diffAb = Math.Abs(sa - sb);
            double diffCd = Math.Abs(sc - sd);
            bool plateauBridgeFlip = diffAb > 0.18 && diffCd <= 0.055;
            bool shorterCliffFlip = diffAb > 0.50 && diffCd > 0.50 &&
                pos[c].DistanceToSquared(pos[d]) < (0.88 * 0.88) * pos[va].DistanceToSquared(pos[vb]);
            if (!plateauBridgeFlip && !shorterCliffFlip)
            {
                continue;
            }

            // Ensure coplanar faces with positive convex quad orientation and quality >= 0.20.
            Vector3d na = norm[va];
            if ((na * norm[vb]) < 0.9995 || (na * norm[c]) < 0.9995 || (na * norm[d]) < 0.9995)
            {
                continue;
            }

            Point3d pa = pos[va];
            Point3d pb = pos[vb];
            Point3d pc = pos[c];
            Point3d pd = pos[d];
            if (!FeatureRefinerStarCommit.IsWellShapedPositiveTri(pa, pd, pc, na, 0.20, out _) ||
                !FeatureRefinerStarCommit.IsWellShapedPositiveTri(pb, pc, pd, na, 0.20, out _))
            {
                continue;
            }

            // Commit flip: tr1 = (a, d, c), tr2 = (b, c, d) 鈥?preserves CCW winding & shared d<->c orientation.
            tris[t1Idx] = new FeatureAwareAdaptiveRefiner.Tri
            {
                V0 = va,
                V1 = d,
                V2 = c,
                OrigFace = tr1.OrigFace,
                SourceFace = tr1.SourceFace,
                SourceSide = tr1.SourceSide,
                QuadDiagCorner = tr1.QuadDiagCorner,
                L0 = la1,
                L1 = ld,
                L2 = lc,
            };
            tris[t2Idx] = new FeatureAwareAdaptiveRefiner.Tri
            {
                V0 = vb,
                V1 = c,
                V2 = d,
                OrigFace = tr2.OrigFace,
                SourceFace = tr2.SourceFace,
                SourceSide = tr2.SourceSide,
                QuadDiagCorner = tr2.QuadDiagCorner,
                L0 = lb1,
                L1 = lc,
                L2 = ld,
            };

            triTouched[t1Idx] = true;
            triTouched[t2Idx] = true;
            existingEdges.Add(newDiagKey);
            flipped++;
        }

        return flipped;
    }

    internal static int RunContourRimSmoothPass(
        List<FeatureAwareAdaptiveRefiner.Tri> tris,
        List<Point3d> pos,
        List<Vector3d> norm,
        List<Point2d> uv,
        List<bool> placed,
        FeatureAwareAdaptiveRefiner.SourceEvaluationProbe? sourceProbe,
        SpatialProjectionPlacement placement,
        SpatialProjectionField processedField,
        double nativeTexelPitch,
        double documentTolerance,
        double[] vertSamples,
        bool[] vertValid,
        int[] vTriOffsets,
        int[] vTriFlat,
        bool[] vEligible)
    {
        int vertCount = pos.Count;
        int triCount = tris.Count;

        var rimEdges = new Dictionary<ulong, byte>(triCount / 8 + 64, EdgeKeyComparer.Instance); // bit 1 = foot rim, bit 2 = crest rim

        void ClassifyTriRimEdge(int u, int w, int opp)
        {
            if (!vertValid[u] || !vertValid[w] || !vertValid[opp])
            {
                return;
            }

            double su = vertSamples[u];
            double sw = vertSamples[w];
            if (Math.Abs(su - sw) > 0.055)
            {
                return;
            }

            double sEdgeMid = 0.5 * (su + sw);
            double so = vertSamples[opp];
            if (so - sEdgeMid >= 0.18)
            {
                ulong k = FeatureRefinerMeshBuilder.CanonicalKey(u, w);
                rimEdges[k] = (byte)((rimEdges.TryGetValue(k, out byte prev) ? prev : 0) | 1);
            }
            else if (sEdgeMid - so >= 0.18)
            {
                ulong k = FeatureRefinerMeshBuilder.CanonicalKey(u, w);
                rimEdges[k] = (byte)((rimEdges.TryGetValue(k, out byte prev) ? prev : 0) | 2);
            }
        }

        for (int t = 0; t < triCount; t++)
        {
            FeatureAwareAdaptiveRefiner.Tri tri = tris[t];
            ClassifyTriRimEdge(tri.V0, tri.V1, tri.V2);
            ClassifyTriRimEdge(tri.V1, tri.V2, tri.V0);
            ClassifyTriRimEdge(tri.V2, tri.V0, tri.V1);
        }

        var footEdges = new List<ulong>(rimEdges.Count / 2 + 16);
        var crestEdges = new List<ulong>(rimEdges.Count / 2 + 16);
        var footDeg = new int[vertCount];
        var crestDeg = new int[vertCount];

        foreach (KeyValuePair<ulong, byte> kv in rimEdges)
        {
            int u = (int)(kv.Key & 0xFFFFFFFF);
            int w = (int)(kv.Key >> 32);
            byte kind = kv.Value;
            if ((kind & 1) != 0)
            {
                footEdges.Add(kv.Key);
                footDeg[u]++;
                footDeg[w]++;
            }

            if ((kind & 2) != 0)
            {
                crestEdges.Add(kv.Key);
                crestDeg[u]++;
                crestDeg[w]++;
            }
        }

        int smoothed = 0;
        smoothed += FeatureRefinerRimChains.FitAndProjectRimChains(
            footEdges,
            footDeg,
            otherKindDeg: crestDeg,
            tris,
            pos,
            norm,
            uv,
            placed,
            sourceProbe,
            placement,
            processedField,
            nativeTexelPitch,
            documentTolerance,
            vertSamples,
            vTriOffsets,
            vTriFlat,
            vEligible);

        smoothed += FeatureRefinerRimChains.FitAndProjectRimChains(
            crestEdges,
            crestDeg,
            otherKindDeg: footDeg,
            tris,
            pos,
            norm,
            uv,
            placed,
            sourceProbe,
            placement,
            processedField,
            nativeTexelPitch,
            documentTolerance,
            vertSamples,
            vTriOffsets,
            vTriFlat,
            vEligible);

        return smoothed;
    }
}
