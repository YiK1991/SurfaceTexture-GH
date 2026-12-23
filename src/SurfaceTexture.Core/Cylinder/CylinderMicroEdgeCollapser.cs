using System;
using System.Collections.Generic;

namespace SurfaceTexture.Grasshopper.Core;

/// <summary>Float32 micro-edge collapse preventing degenerate cylindrical triangles.</summary>
internal static class CylinderMicroEdgeCollapser
{
    internal static int CollapseFloat32MicroEdges(
        CylinderMappingFrame frame,
        TextureField processedField,
        TextureNeutral neutral,
        double height,
        bool inwardNormal,
        double thetaStart,
        double thetaEnd,
        bool isFullClosed,
        double[] cuts,
        double axialStart,
        double axialEnd,
        double snapEpsS,
        List<(double S, double Z)> coords2D,
        List<(int A, int B, int C)> tris2D,
        out bool modifiedCutOrSeam)
    {
        modifiedCutOrSeam = false;
        int sliceCount = cuts.Length - 1;
        double sMin = cuts[0];
        double sMax = cuts[sliceCount];
        double sSpan = sMax - sMin;
        int vertCount = coords2D.Count;
        if (vertCount < 3 || tris2D.Count == 0)
        {
            return 0;
        }

        var lifted = new CylinderDemandMesh.LiftedPoint[vertCount];
        for (int i = 0; i < vertCount; i++)
        {
            lifted[i] = CylinderSurfaceLifter.LiftVertex2D(
                frame, processedField, neutral, height, inwardNormal,
                thetaStart, thetaEnd, isFullClosed, sMin, sMax, coords2D[i].S, coords2D[i].Z);
        }

        var activeTri = new List<bool>(tris2D.Count);
        for (int t = 0; t < tris2D.Count; t++)
        {
            activeTri.Add(true);
        }

        var vertTris = new List<int>[vertCount];
        for (int i = 0; i < vertCount; i++) vertTris[i] = new List<int>(6);
        for (int t = 0; t < tris2D.Count; t++)
        {
            (int ia, int ib, int ic) = tris2D[t];
            vertTris[ia].Add(t);
            vertTris[ib].Add(t);
            vertTris[ic].Add(t);
        }

        List<int>? leftSeamVerts = null;
        List<int>? rightSeamVerts = null;
        if (isFullClosed)
        {
            leftSeamVerts = new List<int>();
            rightSeamVerts = new List<int>();
            for (int i = 0; i < vertCount; i++)
            {
                double s = coords2D[i].S;
                if (s == sMin) leftSeamVerts.Add(i);
                else if (s == sMax) rightSeamVerts.Add(i);
            }
        }

        bool IsLeft(int v) => coords2D[v].S == sMin;
        bool IsRight(int v) => coords2D[v].S == sMax;
        bool IsBot(int v) => coords2D[v].Z == axialStart;
        bool IsTop(int v) => coords2D[v].Z == axialEnd;
        static bool IsCutOrSeamPriority(int pri) => pri == 1 || pri == 3 || pri == 4;

        int BoundaryPriority(int v)
        {
            bool lr = IsLeft(v) || IsRight(v);
            bool bt = IsBot(v) || IsTop(v);
            bool onCut = CylinderRimStationInjector.FindMatchingCutIndex(coords2D[v].S, cuts, sMin, sSpan, sliceCount, snapEpsS) >= 0;
            if (lr && bt) return 5;
            if (lr) return 4;
            if (bt && onCut) return 3;
            if (bt) return 2;
            return onCut ? 1 : 0;
        }

        bool IsCoincident3D(int u, int v)
        {
            CylinderDemandMesh.LiftedPoint pu = lifted[u];
            CylinderDemandMesh.LiftedPoint pv = lifted[v];
            if ((float)pu.Px == (float)pv.Px &&
                (float)pu.Py == (float)pv.Py &&
                (float)pu.Pz == (float)pv.Pz)
            {
                return true;
            }

            return Math.Abs(pu.Px - pv.Px) <= 1e-12 &&
                   Math.Abs(pu.Py - pv.Py) <= 1e-12 &&
                   Math.Abs(pu.Pz - pv.Pz) <= 1e-12;
        }

        int collapseCount = 0;
        var neighborsU = new HashSet<int>();
        var neighborsV = new HashSet<int>();
        var edgeOppVerts = new HashSet<int>();
        var edgeTriIndices = new List<int>(2);
        var scratch = new CylinderEarClipOperations.EarClipScratch();

        var queued = new List<bool>(tris2D.Count);
        var revisitQueue = new Queue<int>(tris2D.Count);
        for (int t = 0; t < tris2D.Count; t++)
        {
            queued.Add(true);
            revisitQueue.Enqueue(t);
        }

        void EnqueueIfActive(int triIdx)
        {
            if (triIdx >= 0 && triIdx < activeTri.Count && activeTri[triIdx] && !queued[triIdx])
            {
                queued[triIdx] = true;
                revisitQueue.Enqueue(triIdx);
            }
        }

        bool[]? activeVert = null;
        Dictionary<(float X, float Y, float Z), int>? f32Buckets = null;

        for (int round = 0; round < 8; round++)
        {
            while (revisitQueue.Count > 0)
            {
                int t = revisitQueue.Dequeue();
                queued[t] = false;
                if (!activeTri[t]) continue;

                (int ta, int tb, int tc) = tris2D[t];
                for (int e = 0; e < 3; e++)
                {
                    int u = e == 0 ? ta : (e == 1 ? tb : tc);
                    int v = e == 0 ? tb : (e == 1 ? tc : ta);
                    if (u == v || !IsCoincident3D(u, v))
                    {
                        continue;
                    }

                    // Strictly forbid merging opposite domain seams (both closed seams and open 2*pi slit boundaries).
                    bool uSeam = IsLeft(u) || IsRight(u);
                    bool vSeam = IsLeft(v) || IsRight(v);
                    if ((sliceCount >= 2 || isFullClosed) && ((IsLeft(u) && IsRight(v)) || (IsRight(u) && IsLeft(v))))
                    {
                        continue;
                    }

                    int pu = BoundaryPriority(u);
                    int pv = BoundaryPriority(v);
                    int keep = pu >= pv ? u : v;
                    int drop = pu >= pv ? v : u;
                    int dropPri = pu >= pv ? pv : pu;

                    // Preserve corners; handle closed-seam Float32 pairs symmetrically across sMin/sMax.
                    if (dropPri == 5) continue;
                    if (isFullClosed && uSeam && vSeam)
                    {
                        if (dropPri == 4 &&
                            CylinderEarClipOperations.TryRemoveClosedSeamPair(
                                drop,
                                sMin,
                                sMax,
                                coords2D[drop].S == sMin ? rightSeamVerts! : leftSeamVerts!,
                                coords2D,
                                tris2D,
                                activeTri,
                                queued,
                                vertTris,
                                scratch,
                                out int seamAddedStart))
                        {
                            for (int nt = seamAddedStart; nt < tris2D.Count; nt++)
                            {
                                EnqueueIfActive(nt);
                            }

                            collapseCount++;
                            modifiedCutOrSeam = true;
                            break;
                        }

                        continue;
                    }

                    int dropCut = CylinderRimStationInjector.FindMatchingCutIndex(coords2D[drop].S, cuts, sMin, sSpan, sliceCount, snapEpsS);
                    int keepCut = dropCut >= 0 ? CylinderRimStationInjector.FindMatchingCutIndex(coords2D[keep].S, cuts, sMin, sSpan, sliceCount, snapEpsS) : -1;
                    bool alignedMove =
                        !((IsLeft(drop) && !IsLeft(keep)) || (IsRight(drop) && !IsRight(keep))) &&
                        !((IsBot(drop) && !IsBot(keep)) || (IsTop(drop) && !IsTop(keep))) &&
                        !(dropCut >= 0 && keepCut != dropCut);

                    if (alignedMove)
                    {
                        edgeTriIndices.Clear();
                        edgeOppVerts.Clear();
                        neighborsU.Clear();
                        neighborsV.Clear();

                        List<int> uList = vertTris[keep];
                        for (int i = 0; i < uList.Count; i++)
                        {
                            int ut = uList[i];
                            if (!activeTri[ut]) continue;
                            (int a, int b, int c) = tris2D[ut];
                            if (a != keep) neighborsU.Add(a);
                            if (b != keep) neighborsU.Add(b);
                            if (c != keep) neighborsU.Add(c);
                        }

                        List<int> vList = vertTris[drop];
                        bool geometryOk = true;
                        for (int i = 0; i < vList.Count; i++)
                        {
                            int vt = vList[i];
                            if (!activeTri[vt]) continue;
                            (int a, int b, int c) = tris2D[vt];
                            if (a != drop) neighborsV.Add(a);
                            if (b != drop) neighborsV.Add(b);
                            if (c != drop) neighborsV.Add(c);

                            bool hasKeep = a == keep || b == keep || c == keep;
                            if (hasKeep)
                            {
                                edgeTriIndices.Add(vt);
                                if (a != keep && a != drop) edgeOppVerts.Add(a);
                                if (b != keep && b != drop) edgeOppVerts.Add(b);
                                if (c != keep && c != drop) edgeOppVerts.Add(c);
                            }
                            else
                            {
                                int na = a == drop ? keep : a;
                                int nb = b == drop ? keep : b;
                                int nc = c == drop ? keep : c;
                                double cross = CylinderDemandMesh.Cross2D(coords2D[na], coords2D[nb], coords2D[nc]);
                                if (!double.IsFinite(cross) || cross <= 0.0)
                                {
                                    geometryOk = false;
                                    break;
                                }
                            }
                        }

                        bool keepOnOuter = IsLeft(keep) || IsRight(keep) || IsBot(keep) || IsTop(keep);
                        bool dropOnOuter = IsLeft(drop) || IsRight(drop) || IsBot(drop) || IsTop(drop);
                        bool canHalfEdgeCollapse =
                            geometryOk &&
                            (edgeTriIndices.Count == 1 || edgeTriIndices.Count == 2) &&
                            !(keepOnOuter && dropOnOuter && edgeTriIndices.Count != 1);

                        if (canHalfEdgeCollapse)
                        {
                            // Link condition: common neighbors of keep and drop must equal opposite edge vertices.
                            int commonCount = 0;
                            bool linkMatches = true;
                            foreach (int nv in neighborsV)
                            {
                                if (neighborsU.Contains(nv))
                                {
                                    commonCount++;
                                    if (!edgeOppVerts.Contains(nv))
                                    {
                                        linkMatches = false;
                                        break;
                                    }
                                }
                            }

                            canHalfEdgeCollapse = linkMatches && commonCount == edgeTriIndices.Count;
                        }

                        if (canHalfEdgeCollapse)
                        {
                            for (int i = 0; i < edgeTriIndices.Count; i++)
                            {
                                activeTri[edgeTriIndices[i]] = false;
                            }

                            for (int i = 0; i < vList.Count; i++)
                            {
                                int vt = vList[i];
                                if (!activeTri[vt]) continue;

                                (int a, int b, int c) = tris2D[vt];
                                int na = a == drop ? keep : a;
                                int nb = b == drop ? keep : b;
                                int nc = c == drop ? keep : c;
                                tris2D[vt] = (na, nb, nc);
                                if (!vertTris[keep].Contains(vt))
                                {
                                    vertTris[keep].Add(vt);
                                }

                                EnqueueIfActive(vt);
                            }

                            for (int i = 0; i < uList.Count; i++)
                            {
                                EnqueueIfActive(uList[i]);
                            }

                            vList.Clear();
                            collapseCount++;
                            if (IsCutOrSeamPriority(pu) || IsCutOrSeamPriority(pv))
                            {
                                modifiedCutOrSeam = true;
                            }

                            break;
                        }
                    }

                    // When collapsing or moving an interior, cut-only, rim-only, or open-seam vertex breaks boundary/cut alignment or flattens fan triangles,
                    // remove it cleanly by ear-clipping its 1-ring (or boundary/cut-half chains) so every cut, rim, and seam edge stays intact.
                    bool allowBoundaryEarClip = dropPri <= 2 || (!isFullClosed && dropPri == 4);
                    if (allowBoundaryEarClip &&
                        CylinderEarClipOperations.TryRemoveVertexByEarClipping(
                            drop,
                            dropPri,
                            dropCut >= 0 ? cuts[dropCut] : 0.0,
                            sMin,
                            sMax,
                            snapEpsS,
                            coords2D,
                            tris2D,
                            activeTri,
                            queued,
                            vertTris,
                            axialStart,
                            axialEnd,
                            scratch,
                            out int addedStart))
                    {
                        for (int nt = addedStart; nt < tris2D.Count; nt++)
                        {
                            EnqueueIfActive(nt);
                        }

                        collapseCount++;
                        if (IsCutOrSeamPriority(dropPri))
                        {
                            modifiedCutOrSeam = true;
                        }

                        break;
                    }
                }
            }

            // Catch any remaining Float32 collisions across non-adjacent active vertices.
            activeVert ??= new bool[vertCount];
            Array.Clear(activeVert, 0, vertCount);
            for (int t = 0; t < tris2D.Count; t++)
            {
                if (!activeTri[t]) continue;
                (int ta, int tb, int tc) = tris2D[t];
                activeVert[ta] = true;
                activeVert[tb] = true;
                activeVert[tc] = true;
            }

            f32Buckets ??= new Dictionary<(float X, float Y, float Z), int>();
            f32Buckets.Clear();

            int roundTrisStart = tris2D.Count;
            bool removedInBuckets = false;
            for (int i = 0; i < vertCount; i++)
            {
                if (!activeVert[i]) continue;
                CylinderDemandMesh.LiftedPoint lp = lifted[i];
                var key = ((float)lp.Px, (float)lp.Py, (float)lp.Pz);
                if (!f32Buckets.TryGetValue(key, out int other) || !CylinderEarClipOperations.HasActiveTriangle(other, activeTri, vertTris))
                {
                    f32Buckets[key] = i;
                    continue;
                }

                if ((sliceCount >= 2 || isFullClosed) && ((IsLeft(i) && IsRight(other)) || (IsRight(i) && IsLeft(other))))
                {
                    continue;
                }

                int pI = BoundaryPriority(i);
                int pO = BoundaryPriority(other);
                if (isFullClosed && ((IsLeft(i) && IsLeft(other)) || (IsRight(i) && IsRight(other))))
                {
                    int seamDrop = pI <= pO ? i : other;
                    if (BoundaryPriority(seamDrop) == 4 &&
                        CylinderEarClipOperations.TryRemoveClosedSeamPair(
                            seamDrop,
                            sMin,
                            sMax,
                            coords2D[seamDrop].S == sMin ? rightSeamVerts! : leftSeamVerts!,
                            coords2D,
                            tris2D,
                            activeTri,
                            queued,
                            vertTris,
                            scratch,
                            out _))
                    {
                        collapseCount++;
                        modifiedCutOrSeam = true;
                        removedInBuckets = true;
                        if (seamDrop == other) f32Buckets[key] = i;
                    }

                    continue;
                }

                int maxEarPri = isFullClosed ? 2 : 4;
                int dropCandidate = -1;
                int dropPriority = -1;
                if (pI < pO && (pI <= 2 || pI == maxEarPri))
                {
                    dropCandidate = i;
                    dropPriority = pI;
                }
                else if (pO < pI && (pO <= 2 || pO == maxEarPri))
                {
                    dropCandidate = other;
                    dropPriority = pO;
                }
                else if (pI <= 2 || pI == maxEarPri)
                {
                    dropCandidate = i;
                    dropPriority = pI;
                }

                int candCutIdx = dropPriority == 1
                    ? CylinderRimStationInjector.FindMatchingCutIndex(coords2D[dropCandidate].S, cuts, sMin, sSpan, sliceCount, snapEpsS)
                    : -1;
                if (dropCandidate >= 0 &&
                    (dropPriority != 1 || candCutIdx >= 0) &&
                    CylinderEarClipOperations.TryRemoveVertexByEarClipping(
                        dropCandidate,
                        dropPriority,
                        candCutIdx >= 0 ? cuts[candCutIdx] : 0.0,
                        sMin,
                        sMax,
                        snapEpsS,
                        coords2D,
                        tris2D,
                        activeTri,
                        queued,
                        vertTris,
                        axialStart,
                        axialEnd,
                        scratch,
                        out _))
                {
                    collapseCount++;
                    if (IsCutOrSeamPriority(dropPriority))
                    {
                        modifiedCutOrSeam = true;
                    }

                    removedInBuckets = true;
                    if (dropCandidate == other)
                    {
                        f32Buckets[key] = i;
                    }
                }
            }

            if (!removedInBuckets)
            {
                break;
            }

            for (int nt = roundTrisStart; nt < tris2D.Count; nt++)
            {
                EnqueueIfActive(nt);
            }
        }

        if (collapseCount > 0)
        {
            int write = 0;
            for (int t = 0; t < tris2D.Count; t++)
            {
                if (activeTri[t])
                {
                    tris2D[write++] = tris2D[t];
                }
            }

            if (write < tris2D.Count)
            {
                tris2D.RemoveRange(write, tris2D.Count - write);
            }

            CylinderSurfaceLifter.Compact2DMesh(coords2D, tris2D);
        }

        return collapseCount;
    }
}
